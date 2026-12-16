/*****************************************************************************\
  FXPAK: snes9x as an emulated FXPAK. See fxpak.h and README.md.

  Structure

  The device runs on its own thread and keeps the firmware's structure: the
  protocol code (a close port of the firmware's usbinterface.c and usbext.c)
  is written in a blocking style, on top of the same two stream rings as
  cdcuser.c (512 bytes in, 1024 bytes out) and the same 64-byte bulk
  endpoints.

  Time

  The device runs in wall-clock time, so that a host on the other end of the
  connection sees real latencies. The MCU has a clock, `vclock`, that every
  modelled operation (an FPGA memory access, a USB interrupt) advances by its
  cost; when vclock gets more than 2 * PACE_AHEAD_NS ahead of the wall clock
  the thread sleeps until it is PACE_AHEAD_NS ahead (the lead absorbs the
  OS's oversleeping). The USB bus is modelled
  lazily: whenever the MCU's clock moves, the bus is advanced to it, moving
  one 64-byte packet per slot between the host connection and the endpoints.

  Emulation normally runs a whole frame in a burst and then sleeps. While a
  host is connected, the emulator instead paces itself per scanline so that
  emulated time tracks the wall clock (within about a millisecond), and the
  device's memory accesses see the SNES state of the right moment. The
  emulator holds `bus` while it executes SNES code; the device takes it for
  each memory access, at a scanline boundary or while the emulator sleeps.
\*****************************************************************************/

#ifdef _WIN32
// before port.h pulls in windows.h, which would otherwise bring in winsock 1
#include <winsock2.h>
#include <ws2tcpip.h>
#include <mmsystem.h>
#ifdef _MSC_VER
#pragma comment(lib, "ws2_32.lib")
#pragma comment(lib, "winmm.lib")
#endif
#endif

#include "fxpak.h"

#ifdef FXPAK_SUPPORT

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <errno.h>
#ifdef __APPLE__
#include <pthread.h>
#include <sys/qos.h>
#endif
#ifndef _WIN32
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <signal.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include "snes9x.h"
#include "memmap.h"
#include "fscompat.h"
#include "sandbox_fs.h"

extern uint8 OpenBus;

bool S9xFxpakEnabled = false;

namespace {

/*****************************************************************************
 * sockets
 *****************************************************************************/

#ifdef _WIN32
typedef SOCKET sock_t;
const sock_t BAD_SOCK = INVALID_SOCKET;
int sock_error() { return WSAGetLastError(); }
bool sock_would_block(int e) { return e == WSAEWOULDBLOCK; }
void sock_close(sock_t s) { closesocket(s); }
bool sock_nonblock(sock_t s) { u_long on = 1; return ioctlsocket(s, FIONBIO, &on) == 0; }
const int SEND_FLAGS = 0;
#else
typedef int sock_t;
const sock_t BAD_SOCK = -1;
int sock_error() { return errno; }
bool sock_would_block(int e) { return e == EAGAIN || e == EWOULDBLOCK || e == EINTR; }
void sock_close(sock_t s) { close(s); }
bool sock_nonblock(sock_t s) { int f = fcntl(s, F_GETFL); return f >= 0 && fcntl(s, F_SETFL, f | O_NONBLOCK) == 0; }
#ifdef MSG_NOSIGNAL
const int SEND_FLAGS = MSG_NOSIGNAL;
#else
const int SEND_FLAGS = 0; // SIGPIPE is ignored instead
#endif
#endif

/* select() on Windows ignores nfds; elsewhere it is the highest fd + 1 */
void fd_add(sock_t s, fd_set *set, int &nfds)
{
    FD_SET(s, set);
#ifndef _WIN32
    if (s + 1 > nfds)
        nfds = s + 1;
#else
    (void)nfds;
#endif
}

typedef int64_t ns_t;

const ns_t US = 1000;
const ns_t MS = 1000 * US;

ns_t wall_ns()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
}

/*****************************************************************************
 * timing model
 *****************************************************************************/

/* Defaults model the FXPAK Pro rev B (LPC1756 at 96 MHz, sd2snes mk3) as
   measured with the firmware's DWT cycle counters and from a host. The
   STM32F401 build
   (mk3-stm32) has not been measured. All can be overridden from the
   environment (see read_params). */
struct Params
{
    /* One byte of an auto-incrementing FPGA memory read: sram_readblock
       waits on FPGA_WAIT_RDY for every byte, about 160 cycles (1.67 us), and
       the rest of the send path adds about 20 cycles. Measured end to end:
       large reads at about 490 KiB/s, and a watcher delivers every frame up
       to 8192 bytes per frame (8448: 97.5% of frames). */
    ns_t read_byte_ns = 1800;
    /* Writes use the same FPGA_WAIT_RDY loop; not measured separately. */
    ns_t write_byte_ns = 1800;
    /* Starting a block access: sram_readblock's own cost (about 4.5 us) plus
       set_mcu_addr (2.8 us). */
    ns_t access_setup_ns = 7300;

    /* The full-speed bus carries at most 19 64-byte bulk packets per 1 ms
       frame; hosts typically schedule fewer for one CDC device. 17 packets
       per frame is about 1.09 MB/s, shared by both directions. */
    ns_t usb_packet_ns = MS / 17;
    /* MCU time the USB interrupt takes to move one packet between the
       endpoint and a ring: USB_WriteEP is about 7 cycles per byte (4.8 us
       for 64 bytes), plus the interrupt's entry and bookkeeping. */
    ns_t usb_irq_ns = 5 * US;
    /* Host latency: a write that finds the OUT direction idle starts at the
       next USB frame boundary, this far apart. Off by default: a 16-byte
       read round trip measured 0.24-0.28 ms on macOS, well inside one 1 ms
       frame. */
    ns_t usb_out_align_ns = 0;

    /* One pass of the game loop besides the USB handler: cli_entrycheck,
       the SNES reset state over SPI. Measured: 52 us for an idle pass. */
    ns_t main_pass_ns = 50 * US;
    /* sram_reliable (256 sram_readlong calls, measured 3.01 ms) runs in the
       game loop every 100 ms; until firmware 9346d85 it ran every pass. */
    ns_t reliable_ns = 3 * MS;
    ns_t reliable_interval_ns = 100 * MS;
    /* snes_main_loop (SRAM CRC for auto-save) runs every 26 ticks of 10 ms. */
    ns_t main_loop_interval_ns = 260 * MS;
    /* Menu loop: sleep_ms(20) per pass. */
    ns_t menu_pass_ns = 20 * MS;

    /* Writing the .srm file: open/seek/close plus the data at about 2 MB/s. */
    ns_t sd_write_fixed_ns = 30 * MS;
    ns_t sd_write_byte_ns = 500;

    /* Filesystem requests ($61-$6F): SD card latency per request and per byte
       read or written. Off unless set. */
    ns_t sd_op_ns = 0;
    ns_t sd_byte_ns = 0;

    /* CMD space (FPGA snescmd block RAM): fpga_set_snescmd_addr (select, 3
       bytes, deselect), then one select/2-3 bytes/deselect per byte. No
       FPGA_WAIT_RDY and no SNES bus slot: it is FPGA block RAM. */
    ns_t cmd_setup_ns = 600;
    ns_t cmd_byte_ns = 500;

    /* enable_hook_holdoff: the FPGA keeps the NMI hooks (and NMI exec) off
       for about 10 s after every SNES reset. 0 disables the hold-off. */
    ns_t hook_holdoff_ns = 10000 * MS;

    /* The config file's enable_autosave. */
    bool autosave = true;

    bool log = true;
    ns_t stats_interval_ns = 0;
};

Params P;

/* How far the device's clock stays ahead of the wall clock when it sleeps
   (it sleeps at twice this), and how far ahead of / behind the wall clock emulated time may get
   before the emulator sleeps / gives up catching up. */
const ns_t PACE_AHEAD_NS = 1 * MS;
const ns_t EMU_AHEAD_NS = 1 * MS;
const ns_t EMU_BEHIND_NS = 4 * MS;


void logf(const char *fmt, ...)
{
    if (!P.log)
        return;
    va_list ap;
    va_start(ap, fmt);
    fprintf(stderr, "[fxpak] ");
    vfprintf(stderr, fmt, ap);
    fputc('\n', stderr);
    va_end(ap);
}

/*****************************************************************************
 * emulator <-> device bus ownership
 *****************************************************************************/

std::mutex bus;
std::atomic<int> bus_wanted{0};

/* Console control requests ($05, $07) handed from the device thread to the
   frontend's thread, which runs them in S9xFxpakPoll. */
std::atomic<const S9xFxpakFrontend *> frontend{nullptr};

/* the frontend's card folder and capacity (S9xFxpakSetSDCard), and the
   folder in use once the device runs (UTF-8) */
std::string sd_card_folder;
uint32_t sd_card_mib = 0;
/* the frontend's port (S9xFxpakSetPort); 0: off */
uint16_t fxpak_port = 0;
std::string sd_folder_in_use;
std::mutex fe_mutex;
enum FeState { FE_IDLE, FE_QUEUED, FE_TAKEN, FE_DONE };
enum FeKind { FE_RESET, FE_BOOT };
struct
{
    FeState state = FE_IDLE;
    FeKind kind = FE_RESET;
    std::string path;
    bool ok = false;
} fe;
/* how long the frontend may take to pick a request up (it may be in a modal
   dialog) before the device gives up on it */
const int64_t FE_TAKE_TIMEOUT_NS = 5000000000LL;
std::atomic<bool> host_connected{false};
std::atomic<bool> quit{false};

/* emulator pacing state (emulator thread only) */
double emu_ns = 0;
ns_t emu_offset = 0;
bool emu_anchored = false;

/* Device side: own the cart memory for one access. Fails only when shutting
   down. */
class BusGuard
{
  public:
    BusGuard()
    {
        bus_wanted.fetch_add(1);
        while (!bus.try_lock())
        {
            if (quit.load())
            {
                bus_wanted.fetch_sub(1);
                return;
            }
            std::this_thread::yield();
        }
        bus_wanted.fetch_sub(1);
        held = true;
    }
    ~BusGuard()
    {
        if (held)
            bus.unlock();
    }
    bool held = false;
};

/*****************************************************************************
 * cart memory and the FPGA's CMD space, shared by the device and the SNES
 * (both only while holding `bus`)
 *****************************************************************************/

/* PSRAM that is neither ROM, SRAM nor the WRAM shadow: zero until written */
std::unordered_map<uint32_t, std::unique_ptr<uint8_t[]>> scratch;

uint8_t *scratch_page(uint32_t page)
{
    auto &p = scratch[page];
    if (!p)
    {
        p.reset(new uint8_t[0x10000]);
        memset(p.get(), 0, 0x10000);
    }
    return p.get();
}

/* FXPAK address -> emulator memory, and the contiguous length there. */
uint8_t *cart_map(uint32_t addr, uint32_t &len, bool write)
{
    if (addr < 0xE00000 && addr < Memory.CalculatedSize)
    {
        len = Memory.CalculatedSize - addr;
        return Memory.ROM + addr;
    }
    if (addr >= 0xE00000 && addr < 0xE00000 + Memory.SRAM_SIZE)
    {
        len = 0xE00000 + Memory.SRAM_SIZE - addr;
        return Memory.SRAM + (addr - 0xE00000);
    }
    if (addr >= 0xF50000 && addr < 0xF70000)
    {
        len = 0xF70000 - addr;
        // The WRAM shadow is filled by snooping CPU writes; writing to it
        // does not reach the SNES's WRAM. Writes are dropped here (unlike on
        // hardware, they do not read back either).
        return write ? nullptr : Memory.RAM + (addr - 0xF50000);
    }
    len = 0x10000 - (addr & 0xFFFF);
    return scratch_page(addr >> 16) + (addr & 0xFFFF);
}

/* CMD space, SNES addresses */
#define FXPAK_CMD_START        (0x2A00)
#define FXPAK_CMD_END          (0x2E00)
#define FXPAK_CMD_EXE          (0x2C00)
#define FXPAK_CMD_MAP          (0x2BB2)

/* The FPGA's 1 KiB snescmd block RAM, seen by the SNES at $2A00-$2DFF in
   banks $00-$3F/$80-$BF while unlocked. Indexed by address bits 9-0, as the
   MCU addresses it. */
uint8_t snescmd[0x400];
bool exe_present = false;   /* $2C00 != 0: the NMI exec hook is armed */
uint8_t map_reg = 0;        /* $2BB2: {Fx_rd, Fx_wr, Ex_rd, Ex_wr, cmd_rd, cmd_wr} */

/* emulator thread only */
bool exe_active = false;    /* the CPU is in the exec hook (exe_unlock) */
double hook_enable_at = 0;  /* emu_ns when the hook hold-off ends */

void snescmd_store(uint16_t addr, uint8_t v)
{
    snescmd[addr & 0x3FF] = v;
    if (addr == FXPAK_CMD_EXE)
        exe_present = v != 0;
    else if (addr == FXPAK_CMD_MAP)
        map_reg = v & 0x3F;
}

/*****************************************************************************
 * the device
 *****************************************************************************/

struct Ring
{
    explicit Ring(uint32_t size) : buf(size), size(size) {}
    uint32_t avail() const { return head - tail; }
    uint32_t space() const { return size - (head - tail); }
    void reset() { head = tail = 0; }
    std::vector<uint8_t> buf;
    uint32_t size;
    uint32_t head = 0, tail = 0;
};

/*****************************************************************************
 * the USB command protocol: opcodes, spaces and flags of usbinterface.c, and
 * the extensions of usbext.c (README.USB-Extensions.md)
 *****************************************************************************/

enum : uint8_t
{
    OP_GET = 0x00,
    OP_PUT,
    OP_VGET,
    OP_VPUT,
    OP_LS,
    OP_MKDIR,
    OP_RM,
    OP_MV,
    OP_RESET,
    OP_BOOT,
    OP_POWER_CYCLE,
    OP_INFO,
    OP_MENU_RESET,
    OP_STREAM,
    OP_TIME,
    OP_RESPONSE,
    OP_CRC = 0x10, /* sd2snes+'s CRC (its src/filecrc.h), with an optional length */
    OP_STAT,
    OP_TRUNCATE,
    OP_SETINFO,
    OP_SRAM,
    OP_WATCH,
    OP_WATCH_GET,
    OP_WATCH_PUT,
    OP_WATCH_END,
};

enum : uint8_t
{
    SPACE_FILE = 0,
    SPACE_SNES,
    SPACE_MSU,
    SPACE_CMD,
    SPACE_CONFIG,
    SPACE_CFG,
};

enum : uint8_t
{
    FLAG_SKIPRESET = 0x01,
    FLAG_ONLYRESET = 0x02,
    FLAG_CLRX = 0x04,
    FLAG_SETX = 0x08,
    FLAG_STREAMBURST = 0x10,
    FLAG_EXT = 0x20,
    FLAG_NORESP = 0x40,
    FLAG_64BDATA = 0x80,
};

#define USB_PKT             (64)
#define USB_BLOCK_SIZE      (512)

/* INFO */
#define FXPAK_FWVER         (0x31554D45u) /* "EMU1" */
#define FXPAK_DEVICE_NAME   "snes9x (emulated FXPAK)"
/* the firmware's current_filename while no game runs (config-mk3) */
#define MENU_FILENAME       "/sd2snes/m3nu.bin"

/* snes.h */
#define SNESCMD_WRAM_CHEATS (0x2AD8)
#define ASM_RTS             (0x60)

/* usbext.c */
#define UX_VERSION          (1)
/* ext_caps (README section 4.1): bits 0, 1 and 3-11, as the firmware's
   but without bit 12: a host here sends a BREAK by reconnecting */
#define UX_CAPS             (0x00000FFB)
#define UX_MAX_WATCHERS     (16)
#define UX_MAX_REGIONS      (256)
#define UX_MAX_MULTI        (126)   /* regions per WATCH_GET / WATCH_PUT */
#define UX_MAX_MULTI_S      (14)    /* the same, in a 64-byte command */
#define UX_SHORT_CMD        (64)
/* GET/PUT+EXT offset, U32BE (sd2snes+'s FILEOFF, NB_USB_FILEOFF_AT) */
#define UX_FILEOFF_AT       (248)
/* $10 CRC: paths per command, and bytes hashed per command (the firmware
   reads for about 100 ms) */
#define UX_CRC_MAX          (16)
#define UX_CRC_BUDGET       (131072)

#define UX_OK               (0x00)
#define UX_BAD_ARGUMENT     (0x80)
#define UX_NOT_AVAILABLE    (0x81)
#define UX_BUSY             (0x82)
#define UX_REJECTED         (0x83)

#define UX_REC_EVENT        (0x01)
#define UX_REC_END          (0x02)
#define UX_REC_GET          (0x03)
#define UX_REC_PUT          (0x04)
#define UX_REC_REJECTED     (0x05)

/* the session ends if the host does not read a record for this long */
const ns_t UX_STALL_NS = 1000 * MS;
/* the host is behind if what the device sent is still not taken this long
   after */
const ns_t UX_BEHIND_NS = 2 * MS;
/* watchers sharing a b_addr share one read of b per pass; b is read again
   once this long has passed since that read */
const ns_t UX_REREAD_NS = 16 * MS;

inline uint32_t get_be(const uint8_t *p, int n)
{
    uint32_t v = 0;
    while (n--)
        v = (v << 8) | *p++;
    return v;
}

inline void put_be(uint8_t *p, uint32_t v, int n)
{
    while (n--)
    {
        p[n] = (uint8_t)v;
        v >>= 8;
    }
}

/* region entries: size u8 << 24 | addr u24, as sent (size 0 = 256) */
inline uint32_t reg_size(uint32_t r) { uint32_t s = r >> 24; return s ? s : 256; }
inline uint32_t reg_addr(uint32_t r) { return r & 0xFFFFFF; }
inline bool reg_valid(uint32_t r, uint8_t space)
{
    uint32_t end = reg_addr(r) + reg_size(r);
    if (space == SPACE_SNES)
        return end <= 0x1000000;
    if (space == SPACE_CMD)
        return end <= 0x10000;
    return false;
}

/* a $16-$18 command with EXT comes in a 64-byte block */
inline bool cmd_short(const uint8_t *c)
{
    return c[4] >= OP_WATCH_GET && c[4] <= OP_WATCH_END && (c[6] & FLAG_EXT);
}

/* the size of a command block, told by its first 64 bytes (usbint_recv_flit) */
inline uint32_t cmd_block_size(const uint8_t *c)
{
    return (c[4] == OP_VGET || c[4] == OP_VPUT || cmd_short(c)) ? UX_SHORT_CMD : USB_BLOCK_SIZE;
}

inline uint32_t multi_max(const uint8_t *c)
{
    return cmd_short(c) ? UX_MAX_MULTI_S : UX_MAX_MULTI;
}

/* a WATCH watcher entry: b_space, b_addr u24, k, n, r_space, R */
const uint32_t UX_WATCHER_SIZE = 8;

/* bytes of a WATCH command past its first block */
inline uint32_t watch_data_len(const uint8_t *c)
{
    uint32_t len = 10 + UX_WATCHER_SIZE * (uint32_t)c[7] + 4 * (((uint32_t)c[8] << 8) | c[9]);
    return len > USB_BLOCK_SIZE ? len - USB_BLOCK_SIZE : 0;
}

/* bytes of WATCH_PUT data past the command block (0 if count is invalid) */
inline uint32_t put_data_len(const uint8_t *c)
{
    uint32_t count = c[7], total = 0;
    if (!count || count > multi_max(c))
        return 0;
    for (uint32_t i = 0; i < count; i++)
        total += c[8 + 4 * i] ? c[8 + 4 * i] : 256;
    uint32_t avail = cmd_block_size(c) - 8 - 4 * count;
    return total > avail ? total - avail : 0;
}

struct ux_watcher
{
    uint32_t b_addr;
    uint8_t b_space;   /* SPACE_SNES or SPACE_CMD */
    uint8_t r_space;   /* the regions' space */
    uint32_t total;    /* bytes of region data in an event */
    uint16_t first;    /* index of its first region in ux_reg */
    uint8_t count;
    uint8_t mask;      /* 2^k - 1 */
    uint8_t n;
    uint8_t last;      /* b at the last evaluation */
    uint8_t skipped;
};

/* The watched bytes, sampled by the emulator at the end of every scanline
   (S9xFxpakScanline), so that a change the device thread's passes would miss
   still fires. The firmware evaluates its watchers on every pass of its main
   loop and sees b hold a value for as little as one pass (tens of
   microseconds); the device thread here runs a pass about once every 250
   microseconds at best, and none while it is busy for longer (the main
   loop's SRAM checksum for auto-save takes about 60 ms with 32 KiB of SRAM),
   so a value b held for less than that (as ALTTP's $12 = 0 between the end
   of a busy frame and the next NMI) went unseen. The device fires for a
   latched change at its next pass, as if the pass had seen it (its reads are
   then as late as that pass), then evaluates b as it is now. Changes to a
   matching value latched while one is pending count as skipped. Guarded by
   bus. */
struct watch_latch
{
    uint32_t b_addr;
    uint8_t b_space;
    uint8_t used;
    uint8_t mask;
    uint8_t n;
    uint8_t seen;      // b at the last scanline
    uint8_t pending;   // b changed to a matching value since the device took the latch
    uint8_t pending_b; // the latest such value
    uint8_t extra;     // further such changes since, which the device counts as skipped
};
watch_latch watch_latches[UX_MAX_WATCHERS];
std::atomic<int> watch_latch_count{0};

/* the byte at addr in space now; the caller holds bus */
static uint8_t latch_read(uint8_t space, uint32_t addr)
{
    if (space == SPACE_CMD)
        return snescmd[addr & 0x3FF];
    uint32_t len;
    uint8_t *p = cart_map(addr & 0xFFFFFF, len, false);
    return p ? *p : 0;
}

class Device
{
  public:
    explicit Device(uint16_t port) : port(port) {}

    bool listen_host();
    /* Serve the file opcodes from this folder, a card of capacity bytes (0:
       the host volume's size). what names the folder's origin in messages;
       create makes the folder if it is missing. */
    bool set_sd_root(const char *dir, const char *what, bool create, uint64_t capacity);
    void run();
    void close_all();

  private:
    /* ---- host connection (TCP on 127.0.0.1) ---- */
    uint16_t port;
    sock_t listen_sock = BAD_SOCK;
    sock_t conn = BAD_SOCK;            /* the open port */
    std::vector<sock_t> waiting;       /* accepted, waiting for conn to close */
    std::string host_pending; /* sent by the device, not yet taken by the socket */

    void accept_hosts();
    void host_connect(sock_t s);
    void host_disconnect(const char *why);
    bool flush_host_pending();
    bool conn_readable();
    void wait_fds(ns_t timeout);

    /* ---- USB bus and CDC endpoints/rings (cdcuser.c) ---- */
    Ring rx{512}, tx{1024};
    uint8_t out_ep[USB_PKT];
    uint32_t out_ep_len = 0;
    bool out_held = false;  /* a received packet waits in the OUT endpoint (host NAKed) */
    uint8_t in_pkt[USB_PKT];
    uint32_t in_pkt_len = 0;
    bool tx_busy = false;   /* a packet is loaded in the IN endpoint */
    bool tx_zlp = false;
    bool tx_flush = false;
    ns_t bus_time = 0;
    bool prefer_in = false;
    /* host controller: the next OUT packet, read from the connection */
    uint8_t host_out[USB_PKT];
    uint32_t host_out_len = 0;
    bool host_out_have = false;
    bool out_idle = true;
    ns_t host_out_start = 0;

    bool usb_try_out();
    bool usb_try_in();
    void usb_advance(ns_t t);
    void rx_pump();
    void tx_try();
    void cdc_poll() { rx_pump(); tx_try(); }
    uint32_t rx_read(uint8_t *dst, uint32_t n);
    uint32_t tx_write(const uint8_t *src, uint32_t n);
    uint8_t *tx_reserve(uint32_t want, uint32_t *n);
    void tx_commit(uint32_t n);
    void tx_flush_now() { tx_flush = true; cdc_poll(); }
    bool tx_idle() const { return tx.avail() == 0 && !tx_busy; }

    /* ---- MCU time ---- */
    ns_t vclock = 0;
    void sync() { ns_t w = wall_ns(); if (vclock < w) vclock = w; }
    void spend(ns_t ns);
    void pace();
    void wait_io(ns_t max_wait, bool jump);
    void mcu_sleep(ns_t ns);

    /* ---- cart memory through the FPGA (memory.c) ---- */
    void mem_copy(uint8_t *buf, uint32_t addr, uint32_t n, bool write);
    void sram_readblock(uint8_t *buf, uint32_t addr, uint16_t n);
    void sram_writeblock(const uint8_t *buf, uint32_t addr, uint16_t n);
    uint8_t sram_readbyte(uint32_t addr);
    uint8_t read_b(const ux_watcher *w);
    void snescmd_readblock(uint8_t *buf, uint16_t addr, uint16_t n);
    void snescmd_writeblock(const uint8_t *buf, uint16_t addr, uint16_t n);

    /* ---- game state ---- */
    bool game_active();
    uint32_t sram_bytes();
    int8_t autosave_override = -1;
    bool autosave_enabled() const { return autosave_override >= 0 ? autosave_override : P.autosave; }
    ns_t next_main_loop = 0;
    ns_t next_reliable = 0;
    uint32_t sram_offset = 0, diffcount = 0, samecount = 0, didnotsave = 0;
    uint64_t sram_crc = 0, sram_crc_old = 0;
    void snes_main_loop();
    void autosave_mark_saved() { diffcount = samecount = didnotsave = 0; }
    void autosave_restart();
    void save_srm();

    /* ---- usbinterface.c ---- */
    bool reset_requested = false;
    bool aborted = false;              /* the port closed, or snes9x quits, during a command */
    uint8_t cmd[USB_BLOCK_SIZE];       /* the command block */
    uint32_t cmd_len = 0, cmd_size = USB_BLOCK_SIZE;
    uint8_t blk[USB_BLOCK_SIZE];       /* a response or data block being built */
    ns_t tx_last = 0;                  /* when the device last handed bytes to the transmit ring */

    void check_connect();
    void reset_all();
    void usb_service();
    bool should_stop();
    int rx_wait(uint8_t *dst, uint32_t n);
    int tx_wait(const uint8_t *src, uint32_t n, ns_t stall);
    int tx_mem(uint8_t space, uint32_t addr, uint32_t n, ns_t stall);
    int tx_zeros(uint32_t n, ns_t stall);
    void wait_for_close(const char *why);
    int recv_data(uint32_t size, uint32_t bs, bool legacy, const std::function<void(const uint8_t *, uint32_t)> &sink);
    uint8_t *rsp_begin();
    void rsp_send(uint8_t status);
    int str_path(const std::string &s, sandbox_fs::Path &out);
    int cmd_path(int off, int max, sandbox_fs::Path &out);
    int open_read(uint8_t id, const sandbox_fs::Path &p, uint32_t &size);
    int rename_entry(const sandbox_fs::Path &from, const sandbox_fs::Path &to);
    void sd_time(uint32_t bytes);
    void handle_cmd();
    void legacy_cmd();
    void legacy_ls(uint32_t bs, bool error, bool root);
    void legacy_file_out(uint32_t offset, uint32_t size, uint32_t bs);
    void legacy_exe(uint32_t addr, uint32_t size);
    void info_fields(uint8_t *r);
    void op_info_ext();
    int frontend_call(FeKind kind, const std::string &path);

    /* ---- usbext.c ---- */
    bool ux_active = false;
    uint8_t ux_nw = 0;
    uint16_t ux_B = 1;                 /* record padding; 1 = packed */
    ux_watcher ux_w[UX_MAX_WATCHERS];
    uint32_t ux_reg[UX_MAX_REGIONS];
    uint8_t ux_raw[UX_MAX_REGIONS * 4];
    bool ux_tx_err = false;
    uint32_t rec_len = 0;

    void op_stat();
    void op_crc();
    void op_truncate();
    void op_setinfo();
    void op_get_ext();
    void op_put_ext();
    void op_mv_ext();
    void op_sram();
    void op_watch();
    uint8_t multi_check();
    void op_watch_get();
    void op_watch_put();
    void ux_session_cmd();
    void ux_end_session();
    void ux_skip_add(ux_watcher *w, uint32_t n);
    void ux_fire(uint8_t wid, uint8_t b);
    void ux_poll();
    void latch_set(uint8_t wid, const ux_watcher *w);
    bool latch_take(uint8_t wid, bool &pending, uint8_t &pb, uint8_t &extra, uint8_t &now);
    void rec_begin(uint8_t tag, uint8_t a, uint8_t b, uint8_t c);
    void rec_put(const uint8_t *p, uint32_t n);
    void rec_mem(uint8_t space, uint32_t addr, uint32_t n);
    void rec_end();
    void rec_fail();

    /* ---- SD card (sandbox_fs) ---- */
    sandbox_fs::Fs sd;

    /* ---- statistics ---- */
    struct
    {
        uint64_t host_in = 0, host_out = 0, requests = 0, events = 0, skips = 0;
        uint64_t latched = 0;     // fires for a change only the scanline latch saw
        uint64_t host_behind = 0; // fires not sent because the host was behind
    } stats;
    ns_t next_stats = 0;
    void print_stats();
};

/*****************************************************************************
 * host connection
 *
 * The device listens on 127.0.0.1. One connection at a time is the open
 * serial port: connecting asserts DTR, and closing drops it, which resets
 * everything. A host sends a BREAK by closing and reconnecting, which has the
 * same effect. Further connections wait, unread, until the current one
 * closes; one that closes while waiting is dropped without effect, so
 * probing the port does not disturb a session.
 *****************************************************************************/

bool Device::listen_host()
{
#ifdef _WIN32
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0)
    {
        logf("WSAStartup failed");
        return false;
    }
#endif
    listen_sock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (listen_sock == BAD_SOCK)
    {
        logf("socket: error %d", sock_error());
        return false;
    }
    int on = 1;
#ifdef _WIN32
    setsockopt(listen_sock, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, (const char *)&on, sizeof(on));
#else
    setsockopt(listen_sock, SOL_SOCKET, SO_REUSEADDR, (const char *)&on, sizeof(on));
#endif
    sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_port = htons(port);
    sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(listen_sock, (const sockaddr *)&sa, sizeof(sa)) != 0 || listen(listen_sock, 4) != 0 ||
        !sock_nonblock(listen_sock))
    {
        logf("listen on 127.0.0.1:%u: error %d", port, sock_error());
        return false;
    }
    logf("listening on 127.0.0.1:%u", port);
    return true;
}

void Device::close_all()
{
    for (sock_t s : waiting)
        sock_close(s);
    waiting.clear();
    if (conn != BAD_SOCK)
        sock_close(conn);
    if (listen_sock != BAD_SOCK)
        sock_close(listen_sock);
    conn = listen_sock = BAD_SOCK;
#ifdef _WIN32
    WSACleanup();
#endif
}

/* true if s's peer has closed (or the socket failed), without consuming data */
bool peer_closed(sock_t s)
{
    char b;
    int n = recv(s, &b, 1, MSG_PEEK);
    if (n > 0)
        return false;
    if (n == 0)
        return true;
    return !sock_would_block(sock_error());
}

/* Accept new connections, drop waiting ones that have closed, and open the
   port for the oldest waiting one once the current one is gone. */
void Device::accept_hosts()
{
    if (listen_sock == BAD_SOCK)
        return;
    for (;;)
    {
        sock_t s = accept(listen_sock, nullptr, nullptr);
        if (s == BAD_SOCK)
            break;
        int on = 1;
        setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char *)&on, sizeof(on));
#ifdef SO_NOSIGPIPE
        setsockopt(s, SOL_SOCKET, SO_NOSIGPIPE, (const char *)&on, sizeof(on));
#endif
        if (!sock_nonblock(s))
        {
            sock_close(s);
            continue;
        }
        waiting.push_back(s);
    }
    if (waiting.empty())
        return;
    for (size_t i = 0; i < waiting.size();)
    {
        if (peer_closed(waiting[i]))
        {
            sock_close(waiting[i]);
            waiting.erase(waiting.begin() + i);
        }
        else
            i++;
    }
    // the current host may have gone without the bus noticing yet
    if (conn != BAD_SOCK && !waiting.empty() && peer_closed(conn))
        host_disconnect("connection closed");
    if (conn == BAD_SOCK && !waiting.empty())
    {
        sock_t s = waiting.front();
        waiting.erase(waiting.begin());
        host_connect(s);
    }
}

void Device::host_connect(sock_t s)
{
    conn = s;
    out_idle = true;
    host_connected.store(true);
    logf("host connected");
}

/* The host closed the port (DTR drop): end any session and forget data
   addressed to it, and anything it sent that the device has not taken. */
void Device::host_disconnect(const char *why)
{
    if (host_connected.load())
        logf("host disconnected (%s)", why);
    host_connected.store(false);
    reset_requested = true;
    host_out_have = false;
    out_held = false;
    out_idle = true;
    if (conn != BAD_SOCK)
        sock_close(conn);
    conn = BAD_SOCK;
    host_pending.clear();
}

bool Device::flush_host_pending()
{
    while (!host_pending.empty())
    {
        if (conn == BAD_SOCK)
            return false;
        int n = send(conn, host_pending.data(), (int)host_pending.size(), SEND_FLAGS);
        if (n > 0)
        {
            host_pending.erase(0, n);
            continue;
        }
        if (n < 0 && !sock_would_block(sock_error()))
            host_disconnect("send failed");
        return false;
    }
    return true;
}

/* the host has sent data (or closed) that the device has not read */
bool Device::conn_readable()
{
    if (conn == BAD_SOCK)
        return false;
    fd_set rfds;
    FD_ZERO(&rfds);
    int nfds = 0;
    fd_add(conn, &rfds, nfds);
    struct timeval tv = {0, 0};
    return select(nfds, &rfds, nullptr, nullptr, &tv) > 0;
}

/* Wait up to timeout for something to happen on the sockets the device would
   react to right now. */
void Device::wait_fds(ns_t timeout)
{
    fd_set rfds, wfds;
    FD_ZERO(&rfds);
    FD_ZERO(&wfds);
    int nfds = 0;
    if (listen_sock != BAD_SOCK)
        fd_add(listen_sock, &rfds, nfds);
    // only wake for input that the OUT endpoint can take
    if (conn != BAD_SOCK && !out_held && !host_out_have)
        fd_add(conn, &rfds, nfds);
    if (!host_pending.empty() && conn != BAD_SOCK)
        fd_add(conn, &wfds, nfds);
    if (timeout < 0)
        timeout = 0;
    struct timeval tv;
    tv.tv_sec = (long)(timeout / 1000000000);
    tv.tv_usec = (long)((timeout % 1000000000) / 1000);
#ifdef _WIN32
    // Winsock fails select() with no sockets at all
    if (listen_sock == BAD_SOCK && conn == BAD_SOCK)
    {
        std::this_thread::sleep_for(std::chrono::nanoseconds(timeout));
        return;
    }
#endif
    select(nfds, &rfds, &wfds, nullptr, &tv);
    accept_hosts();
}

/*****************************************************************************
 * USB bus and CDC endpoints
 *****************************************************************************/

/* The host sends one OUT packet, if it has data and the endpoint is free. */
bool Device::usb_try_out()
{
    if (out_held || conn == BAD_SOCK)
        return false;
    if (!host_out_have)
    {
        int n = recv(conn, (char *)host_out, sizeof(host_out), 0);
        if (n == 0)
        {
            host_disconnect("connection closed");
            return false;
        }
        if (n < 0)
        {
            if (!sock_would_block(sock_error()))
                host_disconnect("receive failed");
            else
                out_idle = true;
            return false;
        }
        host_out_len = n;
        host_out_have = true;
        host_out_start = 0;
        if (out_idle && P.usb_out_align_ns > 0)
            host_out_start = (bus_time / P.usb_out_align_ns + 1) * P.usb_out_align_ns;
        out_idle = false;
    }
    if (bus_time < host_out_start)
        return false;
    host_out_have = false;
    stats.host_in += host_out_len;
    // the USB IRQ (cdc_rx_pump)
    vclock += P.usb_irq_ns;
    memcpy(out_ep, host_out, host_out_len);
    out_ep_len = host_out_len;
    out_held = true;
    rx_pump();
    return true;
}

/* The host takes one IN packet, if one is loaded and the host is reading. */
bool Device::usb_try_in()
{
    if (!flush_host_pending())
        return false;
    if (!tx_busy)
        tx_try();
    if (!tx_busy)
        return false;
    if (conn == BAD_SOCK)
        return false;
    if (in_pkt_len)
    {
        int n = send(conn, (const char *)in_pkt, (int)in_pkt_len, SEND_FLAGS);
        if (n < 0)
        {
            if (!sock_would_block(sock_error()))
                host_disconnect("send failed");
            // would block: the host is not reading, the packet stays
            return false;
        }
        if ((uint32_t)n < in_pkt_len)
            host_pending.append((const char *)in_pkt + n, in_pkt_len - n);
        stats.host_out += in_pkt_len;
    }
    tx_busy = false;
    // the USB IRQ (cdc_tx_try on IN completion)
    vclock += P.usb_irq_ns;
    tx_try();
    return true;
}

/* Run the bus up to time t: one packet per slot, alternating direction when
   both have something to send. */
void Device::usb_advance(ns_t t)
{
    while (bus_time + P.usb_packet_ns <= t)
    {
        bool did;
        if (prefer_in)
            did = usb_try_in() || usb_try_out();
        else
            did = usb_try_out() || usb_try_in();
        prefer_in = !prefer_in;
        if (!did)
        {
            bus_time = t;
            break;
        }
        bus_time += P.usb_packet_ns;
    }
}

/* cdc_rx_pump: move a held OUT packet into the ring if it fits. */
void Device::rx_pump()
{
    if (!out_held)
        return;
    // hold everything until the main loop has completed the reset
    if (reset_requested)
        return;
    if (rx.space() < USB_PKT)
        return;
    for (uint32_t i = 0; i < out_ep_len; i++)
        rx.buf[(rx.head + i) & (rx.size - 1)] = out_ep[i];
    rx.head += out_ep_len;
    out_held = false;
}

/* cdc_tx_try: load the IN endpoint: a full packet whenever 64 bytes are
   queued, a partial packet or the terminating zero-length packet only when a
   flush was requested. */
void Device::tx_try()
{
    if (tx_busy)
        return;
    uint32_t avail = tx.avail();
    if (avail >= USB_PKT || (avail && tx_flush))
    {
        uint32_t n = avail < USB_PKT ? avail : USB_PKT;
        for (uint32_t i = 0; i < n; i++)
            in_pkt[i] = tx.buf[(tx.tail + i) & (tx.size - 1)];
        tx.tail += n;
        in_pkt_len = n;
        tx_zlp = (n == USB_PKT);
        tx_busy = true;
    }
    else if (!avail && tx_flush)
    {
        if (tx_zlp)
        {
            tx_zlp = false;
            in_pkt_len = 0;
            tx_busy = true;
        }
        else
            tx_flush = false;
    }
}

uint32_t Device::rx_read(uint8_t *dst, uint32_t n)
{
    uint32_t avail = rx.avail();
    if (n > avail)
        n = avail;
    for (uint32_t i = 0; i < n; i++)
        dst[i] = rx.buf[(rx.tail + i) & (rx.size - 1)];
    rx.tail += n;
    return n;
}

uint32_t Device::tx_write(const uint8_t *src, uint32_t n)
{
    uint32_t space = tx.space();
    if (n > space)
        n = space;
    for (uint32_t i = 0; i < n; i++)
        tx.buf[(tx.head + i) & (tx.size - 1)] = src[i];
    tx.head += n;
    if (!tx_busy && tx.avail() >= USB_PKT)
        cdc_poll();
    return n;
}

/* CDC_TxReserve: contiguous free space at the head of the transmit ring, for
   filling in place (then tx_commit). Returns the space and its size in *n,
   or n = 0 if it is smaller than min(want, TX_MIN_RESERVE) and could grow by
   waiting: a space cut short by the end of the ring is always returned. */
const uint32_t TX_MIN_RESERVE = 256;

uint8_t *Device::tx_reserve(uint32_t want, uint32_t *n)
{
    uint32_t off = tx.head & (tx.size - 1);
    uint32_t contig = tx.size - off;
    uint32_t min = want < TX_MIN_RESERVE ? want : TX_MIN_RESERVE;
    uint32_t got = std::min(tx.space(), contig);
    if (got > want)
        got = want;
    if (got < min && got < contig)
        got = 0;
    *n = got;
    return &tx.buf[off];
}

/* CDC_TxCommit: queue n bytes written in place at the space tx_reserve
   returned. */
void Device::tx_commit(uint32_t n)
{
    tx.head += n;
    // start sending as soon as a full packet is queued
    if (!tx_busy && tx.avail() >= USB_PKT)
        cdc_poll();
}

/*****************************************************************************
 * MCU time
 *****************************************************************************/

/* The MCU is busy for ns. */
void Device::spend(ns_t ns)
{
    sync();
    vclock += ns;
    usb_advance(vclock);
    pace();
}

/* Sleep while the MCU's clock is more than 2 * PACE_AHEAD_NS ahead of the
   wall clock. */
void Device::pace()
{
    ns_t ahead = vclock - wall_ns();
    // sleep down to PACE_AHEAD_NS ahead, not to 0: the lead left absorbs
    // the OS's oversleeping, which would otherwise be lost MCU time
    if (ahead > 2 * PACE_AHEAD_NS)
        std::this_thread::sleep_for(std::chrono::nanoseconds(ahead - PACE_AHEAD_NS));
}

/* The MCU waits for the USB bus (CDC_Poll in a loop). If the bus has a packet
   to move, time jumps to when it is done (jump) or the thread waits for it;
   otherwise wait for the host for at most max_wait. */
void Device::wait_io(ns_t max_wait, bool jump)
{
    sync();
    usb_advance(vclock);
    cdc_poll();

    bool pending = tx_busy && conn != BAD_SOCK && host_pending.empty();
    ns_t done = bus_time + P.usb_packet_ns;
    if (!out_held && host_out_have)
    {
        if (!pending)
            done = std::max(bus_time, host_out_start) + P.usb_packet_ns;
        pending = true;
    }
    if (!pending && !out_held)
        pending = conn_readable();
    if (pending)
    {
        if (jump)
        {
            if (vclock < done)
                vclock = done;
            usb_advance(vclock);
            cdc_poll();
            pace();
        }
        else
        {
            ns_t w = wall_ns();
            if (done > w)
                std::this_thread::sleep_for(std::chrono::nanoseconds(std::min(done - w, max_wait)));
        }
        accept_hosts();
        return;
    }
    wait_fds(max_wait);
}

/* The MCU sleeps; the USB interrupt keeps running. */
void Device::mcu_sleep(ns_t ns)
{
    sync();
    ns_t until = vclock + ns;
    while (!quit.load() && !reset_requested)
    {
        ns_t w = wall_ns();
        if (w >= until)
            break;
        usb_advance(w);
        wait_fds(std::min(until - w, 1 * MS));
    }
    sync();
}

/*****************************************************************************
 * cart memory
 *****************************************************************************/

void Device::mem_copy(uint8_t *buf, uint32_t addr, uint32_t n, bool write)
{
    BusGuard g;
    if (!g.held)
    {
        if (!write)
            memset(buf, 0, n);
        return;
    }
    while (n)
    {
        uint32_t len;
        uint8_t *p = cart_map(addr & 0xFFFFFF, len, write);
        if (len > n)
            len = n;
        if (write)
        {
            if (p)
                memcpy(p, buf, len);
        }
        else
            memcpy(buf, p, len);
        buf += len;
        addr += len;
        n -= len;
    }
}

void Device::sram_readblock(uint8_t *buf, uint32_t addr, uint16_t n)
{
    mem_copy(buf, addr, n, false);
    spend(P.access_setup_ns + n * P.read_byte_ns);
}

void Device::sram_writeblock(const uint8_t *buf, uint32_t addr, uint16_t n)
{
    mem_copy(const_cast<uint8_t *>(buf), addr, n, true);
    spend(P.access_setup_ns + n * P.write_byte_ns);
}

uint8_t Device::sram_readbyte(uint32_t addr)
{
    uint8_t b;
    mem_copy(&b, addr, 1, false);
    spend(P.access_setup_ns + P.read_byte_ns);
    return b;
}

/* a watcher's b, from its space */
uint8_t Device::read_b(const ux_watcher *w)
{
    if (w->b_space == SPACE_CMD)
    {
        uint8_t b;
        snescmd_readblock(&b, (uint16_t)w->b_addr, 1);
        return b;
    }
    return sram_readbyte(w->b_addr);
}

void Device::snescmd_readblock(uint8_t *buf, uint16_t addr, uint16_t n)
{
    {
        BusGuard g;
        for (uint16_t i = 0; i < n; i++)
            buf[i] = g.held ? snescmd[(addr + i) & 0x3FF] : 0;
    }
    spend(P.cmd_setup_ns + n * P.cmd_byte_ns);
}

void Device::snescmd_writeblock(const uint8_t *buf, uint16_t addr, uint16_t n)
{
    {
        BusGuard g;
        if (g.held)
        {
            for (uint16_t i = 0; i < n; i++)
                snescmd_store(addr + i, buf[i]);
        }
    }
    spend(P.cmd_setup_ns + n * P.cmd_byte_ns);
}

/*****************************************************************************
 * game state
 *****************************************************************************/

bool Device::game_active()
{
    return Memory.CalculatedSize > 0 && !Settings.StopEmulation;
}

uint32_t Device::sram_bytes()
{
    // SRAMSize is the header's size code; same formula snes9x uses
    return Memory.SRAMSize ? (1u << (Memory.SRAMSize + 3)) * 128 : 0;
}

/* Write the .srm file: the MCU reads SRAM through the FPGA and writes the SD
   card. The real file is written too. */
void Device::save_srm()
{
    uint32_t size = sram_bytes();
    {
        BusGuard g;
        if (g.held)
            Memory.SaveSRAM(S9xGetFilename(".srm", SRAM_DIR).c_str());
    }
    spend(P.access_setup_ns + size * P.read_byte_ns);
    // the SD write: the MCU is blocked, but the USB IRQ runs
    mcu_sleep(P.sd_write_fixed_ns + size * P.sd_write_byte_ns);
}

/* a new game: the auto-save state starts again */
void Device::autosave_restart()
{
    diffcount = samecount = didnotsave = sram_offset = 0;
    sram_crc = sram_crc_old = 0;
}

/* snes.c snes_main_loop: CRC up to 64 KiB of SRAM per call; save when the
   contents changed and have then been stable for 5 calls. */
void Device::snes_main_loop()
{
    uint32_t size = sram_bytes();
    if (size && autosave_enabled())
    {
        uint32_t crc_bytes = std::min<uint32_t>(size - sram_offset, 0x10000);
        std::vector<uint8_t> data(crc_bytes);
        mem_copy(data.data(), 0xE00000 + sram_offset, crc_bytes, false);
        spend(P.access_setup_ns + crc_bytes * P.read_byte_ns);
        // sram_reliable, checked before saving
        spend(P.reliable_ns);
        // FNV-1a stands in for the CRC: only change detection matters
        uint64_t h = sram_crc ? sram_crc : 1469598103934665603ull;
        for (uint8_t c : data)
            h = (h ^ c) * 1099511628211ull;
        sram_crc = h;
        sram_offset += crc_bytes;
        if (sram_offset >= size)
        {
            if (sram_crc != sram_crc_old)
            {
                if (samecount)
                    diffcount = 1;
                else
                {
                    diffcount++;
                    didnotsave++;
                }
                samecount = 0;
            }
            else
                samecount++;
            if (diffcount >= 1 && samecount == 5)
            {
                logf("auto-save: SRAM changed, writing .srm");
                save_srm();
                didnotsave = 0;
            }
            if (didnotsave > 50)
            {
                logf("auto-save: periodic save");
                diffcount = 0;
                save_srm();
                didnotsave = 0;
            }
            sram_offset = 0;
            sram_crc_old = sram_crc;
            sram_crc = 0;
        }
    }
    else
    {
        diffcount = samecount = didnotsave = sram_offset = 0;
        sram_crc = 0;
    }
}


/* zlib's crc32(crc, buf, len) */
static uint32_t fxpak_crc32(uint32_t crc, const uint8_t *p, size_t n)
{
    static uint32_t table[256];
    if (!table[1])
        for (uint32_t i = 0; i < 256; i++)
        {
            uint32_t c = i;
            for (int k = 0; k < 8; k++)
                c = (c & 1) ? 0xEDB88320u ^ (c >> 1) : c >> 1;
            table[i] = c;
        }
    crc = ~crc;
    while (n--)
        crc = table[(crc ^ *p++) & 0xFF] ^ (crc >> 8);
    return ~crc;
}

/*****************************************************************************
 * usbinterface.c: command reception, connection state
 *
 * The firmware receives commands in its USB interrupt and runs them in its
 * main loop, one per pass; data phases run while the main loop waits. Here
 * the device thread does both in the firmware's order, in a blocking style:
 * a command's data phase is received or sent before the next pass.
 *****************************************************************************/

void Device::reset_all()
{
    cmd_len = 0;
    aborted = false;
    // usbext_close: ends the watch session, clears the auto-save override
    ux_end_session();
    autosave_override = -1;
    // files a command had open are closed, keeping what was written to them
    sd.close_all();
    rx.reset();
    tx.reset();
    // CDC_block_conf: a packet loaded in the IN endpoint is for nobody now
    tx_busy = false;
    in_pkt_len = 0;
    tx_zlp = false;
    tx_flush = false;
    reset_requested = false;
    logf("reset");
    cdc_poll();
}

/* usbint_check_connect: closing the port resets all command state. The
   firmware then drops received packets until one begins with 'USBA', since
   data the old connection still had on its way may follow; a new TCP
   connection carries nothing of the old one, so here the first bytes of the
   next connection are always a command. */
void Device::check_connect()
{
    if (reset_requested)
        reset_all();
    cdc_poll();
}

bool Device::should_stop()
{
    if (reset_requested || quit.load())
        aborted = true;
    return aborted;
}

/* Receive n bytes (dst null: discard them). The firmware waits for a data
   phase for as long as it takes, until the port closes. -1 if it closed. */
int Device::rx_wait(uint8_t *dst, uint32_t n)
{
    uint8_t scratch_buf[USB_PKT];
    while (n)
    {
        if (should_stop())
            return -1;
        uint32_t got = rx_read(dst ? dst : scratch_buf, dst ? n : std::min<uint32_t>(n, sizeof(scratch_buf)));
        if (got)
        {
            if (dst)
                dst += got;
            n -= got;
            continue;
        }
        cdc_poll();
        wait_io(1 * MS, true);
    }
    return 0;
}

/* Send n bytes. stall: give up when the host has taken nothing for this
   long (records); 0: wait until the port closes (responses and data). */
int Device::tx_wait(const uint8_t *src, uint32_t n, ns_t stall)
{
    sync();
    ns_t last = vclock;
    while (n)
    {
        if (should_stop())
            return -1;
        uint32_t put = tx_write(src, n);
        if (put)
        {
            src += put;
            n -= put;
            last = tx_last = vclock;
            continue;
        }
        cdc_poll();
        if (stall && vclock - last > stall)
            return -1;
        wait_io(1 * MS, true);
    }
    return 0;
}

/* Send n bytes of memory, read straight into the transmit ring. The MSU and
   config spaces read as zeros. */
int Device::tx_mem(uint8_t space, uint32_t addr, uint32_t n, ns_t stall)
{
    sync();
    ns_t last = vclock;
    while (n)
    {
        if (should_stop())
            return -1;
        uint32_t k;
        uint8_t *dst = tx_reserve(n, &k);
        if (k)
        {
            if (space == SPACE_SNES)
                sram_readblock(dst, addr, (uint16_t)k);
            else if (space == SPACE_CMD)
                snescmd_readblock(dst, (uint16_t)addr, (uint16_t)k);
            else
                memset(dst, 0, k);
            tx_commit(k);
            addr += k;
            n -= k;
            last = tx_last = vclock;
            continue;
        }
        cdc_poll();
        if (stall && vclock - last > stall)
            return -1;
        wait_io(1 * MS, true);
    }
    return 0;
}

int Device::tx_zeros(uint32_t n, ns_t stall)
{
    static const uint8_t zeros[USB_BLOCK_SIZE] = {0};
    while (n)
    {
        uint32_t k = std::min<uint32_t>(n, sizeof(zeros));
        if (tx_wait(zeros, k, stall))
            return -1;
        n -= k;
    }
    return 0;
}

/* The firmware cannot finish some legacy commands (a GET of 0 bytes, of a
   file it could not open, ...): it sends nothing more and accepts no more
   commands until the port closes. The emulator does the same. */
void Device::wait_for_close(const char *why)
{
    logf("%s: the firmware now waits until the port closes", why);
    while (!should_stop())
        mcu_sleep(10 * MS);
}

/* A data phase of size bytes in blocks of bs, the last one padded. The
   legacy PUT and VPUT take at least one block, even for 0 bytes. sink gets
   the data, without the padding. */
int Device::recv_data(uint32_t size, uint32_t bs, bool legacy, const std::function<void(const uint8_t *, uint32_t)> &sink)
{
    uint32_t done = 0;
    if (!size && !legacy)
        return 0;
    do
    {
        if (rx_wait(blk, bs))
            return -1;
        uint32_t n = std::min(bs, size - done);
        if (n)
            sink(blk, n);
        done += n;
    } while (done < size);
    return 0;
}

uint8_t *Device::rsp_begin()
{
    memset(blk, 0, USB_BLOCK_SIZE);
    memcpy(blk, "USBA", 4);
    blk[4] = OP_RESPONSE;
    return blk;
}

void Device::rsp_send(uint8_t status)
{
    blk[5] = status;
    if (!tx_wait(blk, USB_BLOCK_SIZE, 0))
        tx_flush_now();
}

/* The firmware handles a command once its whole block is in; the first 64
   bytes tell the block's size. A block that does not begin with 'USBA' is
   dropped, as the data of a PUT rejected in a watch session is. One command
   per pass; a pass without one evaluates the watchers of an open session
   (usbint_handler). */
void Device::usb_service()
{
    cdc_poll();
    if (cmd_len < USB_PKT)
    {
        cmd_len += rx_read(cmd + cmd_len, USB_PKT - cmd_len);
        if (cmd_len == USB_PKT)
            cmd_size = cmd_block_size(cmd);
    }
    if (cmd_len >= USB_PKT && cmd_len < cmd_size)
        cmd_len += rx_read(cmd + cmd_len, cmd_size - cmd_len);
    if (cmd_len >= USB_PKT && cmd_len == cmd_size)
    {
        cmd_len = 0;
        // fields of a 64-byte command past its end read as 0
        memset(cmd + cmd_size, 0, USB_BLOCK_SIZE - cmd_size);
        if (memcmp(cmd, "USBA", 4) == 0)
        {
            stats.requests++;
            handle_cmd();
        }
        tx_flush_now();
        return;
    }
    if (ux_active)
        ux_poll();
}

/* usbint_handler_cmd, with usbext_cmd at its top */
void Device::handle_cmd()
{
    uint8_t op = cmd[4], space = cmd[5], flags = cmd[6];

    if (ux_active)
    {
        ux_session_cmd();
        return;
    }
    if (op == OP_INFO && (flags & FLAG_EXT))
    {
        op_info_ext();
        return;
    }
    if (space == SPACE_FILE && (flags & FLAG_EXT))
    {
        switch (op)
        {
            case OP_GET: op_get_ext(); return;
            case OP_PUT: op_put_ext(); return;
            case OP_MV:  op_mv_ext();  return;
            default: break;
        }
    }
    switch (op)
    {
        case OP_CRC:      op_crc(); return;
        case OP_STAT:     op_stat(); return;
        case OP_TRUNCATE: op_truncate(); return;
        case OP_SETINFO:  op_setinfo(); return;
        case OP_SRAM:     op_sram(); return;
        case OP_WATCH:    op_watch(); return;
        case OP_WATCH_GET:
        case OP_WATCH_PUT:
        case OP_WATCH_END:
            // no session
            rsp_begin();
            rsp_send(UX_NOT_AVAILABLE);
            return;
        default: break;
    }
    legacy_cmd();
}

/*****************************************************************************
 * paths
 *
 * FatFs's names are code page 1252 bytes; paths are relative to the root
 * unless they begin with '/', and may contain "." and ".." (_FS_RPATH 2).
 *****************************************************************************/

int Device::str_path(const std::string &raw, sandbox_fs::Path &out)
{
    using namespace sandbox_fs;
    if (!sd.enabled())
        return FR_NOT_READY;
    std::string s;
    if (!cp1252_to_utf8((const uint8_t *)raw.data(), raw.size(), s))
        return FR_INVALID_NAME;
    // "." and "..", and empty components (a trailing '/', "//")
    std::vector<std::string> parts;
    size_t at = 0;
    while (at <= s.size())
    {
        size_t end = s.find('/', at);
        if (end == std::string::npos)
            end = s.size();
        std::string c = s.substr(at, end - at);
        if (c == "..")
        {
            if (!parts.empty())
                parts.pop_back();
        }
        else if (!c.empty() && c != ".")
            parts.push_back(c);
        at = end + 1;
    }
    std::string norm;
    for (const std::string &c : parts)
        norm += "/" + c;
    if (norm.empty())
        norm = "/";
    if (!check_path((const uint8_t *)norm.data(), norm.size(), out))
        return FR_INVALID_NAME;
    return FR_OK;
}

/* The path at cmd[off], NUL-terminated within max bytes: FR_OK,
   UX_BAD_ARGUMENT (no NUL), FR_INVALID_NAME or FR_NOT_READY (no card). */
int Device::cmd_path(int off, int max, sandbox_fs::Path &out)
{
    const uint8_t *p = cmd + off;
    const uint8_t *z = (const uint8_t *)memchr(p, 0, max);
    if (!z)
        return UX_BAD_ARGUMENT;
    return str_path(std::string((const char *)p, z - p), out);
}

/* sandbox_fs's own results as FatFs would give them */
static int fr(int r)
{
    if (r == sandbox_fs::RES_BAD_PATH)
        return sandbox_fs::FR_INVALID_NAME;
    if (r == sandbox_fs::RES_DISK_FULL)
        return sandbox_fs::FR_DENIED;
    return r;
}

/* f_open(FA_READ): a folder gives FR_NO_FILE */
int Device::open_read(uint8_t id, const sandbox_fs::Path &p, uint32_t &size)
{
    using namespace sandbox_fs;
    Entry e;
    int r = p.empty() ? FR_NO_FILE : fr(sd.stat(p, e));
    if (r == FR_OK && (e.attr & AM_DIR))
        r = FR_NO_FILE;
    if (r == FR_OK)
        r = fr(sd.open_file(id, p, 0x01, size));
    return r;
}

static bool same_entry(const sandbox_fs::Path &a, const sandbox_fs::Path &b)
{
    if (a.size() != b.size())
        return false;
    for (size_t i = 0; i < a.size(); i++)
        if (!sandbox_fs::name_equal(a[i], b[i]))
            return false;
    return true;
}

/* f_rename: the destination must not exist, also when it is the source
   itself (this FatFs has no case-only rename). Moving a folder into itself
   is refused (FatFs does not check; it would lose the folder). */
int Device::rename_entry(const sandbox_fs::Path &from, const sandbox_fs::Path &to)
{
    using namespace sandbox_fs;
    if (from.empty() || to.empty())
        return FR_INVALID_NAME;
    if (same_entry(from, to))
    {
        Entry e;
        int r = fr(sd.stat(from, e));
        return r == FR_OK ? FR_EXIST : r;
    }
    bool inside = to.size() > from.size();
    for (size_t i = 0; inside && i < from.size(); i++)
        inside = name_equal(from[i], to[i]);
    if (inside)
        return FR_DENIED;
    return fr(sd.rename(from, to, false));
}

/* SD card timing (off unless set): per request, and per byte */
void Device::sd_time(uint32_t bytes)
{
    ns_t t = P.sd_op_ns + (ns_t)bytes * P.sd_byte_ns;
    if (t)
        mcu_sleep(t);
}

/*****************************************************************************
 * the legacy commands (usbint_handler_cmd, usbint_handler_dat)
 *****************************************************************************/

void Device::legacy_cmd()
{
    using namespace sandbox_fs;
    uint8_t op = cmd[4], space = cmd[5], flags = cmd[6];
    uint32_t bs = (flags & FLAG_64BDATA) ? 64 : USB_BLOCK_SIZE;
    uint32_t size = get_be(cmd + 252, 4), total = size, offset = 0;
    uint32_t vaddr[8], vsize[8];
    int error = 0;
    bool file_open = false;
    Path path;

    if (space == SPACE_FILE && op <= OP_MV && op != OP_VGET && op != OP_VPUT)
        sd_time(0);

    switch (op)
    {
        case OP_GET:
            if (space == SPACE_FILE)
            {
                // error |= f_stat; size = fsize; error |= f_open
                Entry e;
                int r = cmd_path(256, 256, path);
                if (r == UX_BAD_ARGUMENT)
                    r = FR_INVALID_NAME;
                if (r == FR_OK)
                    r = path.empty() ? FR_INVALID_NAME : fr(sd.stat(path, e));
                size = total = r == FR_OK ? e.size : 0;
                int o = r;
                if (r == FR_OK)
                {
                    uint32_t sz;
                    o = (e.attr & AM_DIR) ? FR_NO_FILE : fr(sd.open_file(0, path, 0x01, sz));
                }
                error = r | o;
                file_open = o == FR_OK;
            }
            else if (space == SPACE_CFG)
            {
                // no configuration file: the key is not found
                error = 1;
                size = total = 1;
            }
            else
                offset = get_be(cmd + 256, 4);
            break;
        case OP_PUT:
            if (space == SPACE_FILE)
            {
                // error = f_open(FA_WRITE | FA_CREATE_ALWAYS)
                int r = cmd_path(256, 256, path);
                if (r == UX_BAD_ARGUMENT)
                    r = FR_INVALID_NAME;
                uint32_t sz;
                if (r == FR_OK)
                    r = path.empty() ? FR_INVALID_NAME : fr(sd.open_file(0, path, 0x0A, sz));
                error = r;
                file_open = r == FR_OK;
            }
            else
                offset = get_be(cmd + 256, 4);
            break;
        case OP_VGET:
        case OP_VPUT:
            error = space == SPACE_FILE;
            if (!error)
            {
                total = 0;
                for (int i = 0; i < 8; i++)
                {
                    vsize[i] = cmd[32 + 4 * i];
                    vaddr[i] = get_be(cmd + 33 + 4 * i, 3);
                    total += vsize[i];
                }
            }
            break;
        case OP_LS:
        {
            int r = cmd_path(256, 256, path);
            if (r == FR_OK)
                r = fr(sd.open_dir(1, path));
            error |= r != FR_OK;
            size = total = 1;
            break;
        }
        case OP_MKDIR:
        {
            int r = cmd_path(256, 256, path);
            if (r == FR_OK)
                r = path.empty() ? FR_EXIST : fr(sd.mkdir(path, false, false));
            error |= r != FR_OK;
            break;
        }
        case OP_RM:
        {
            int r = cmd_path(256, 256, path);
            if (r == FR_OK)
                r = path.empty() ? FR_DENIED : fr(sd.remove(path));
            error |= r != FR_OK;
            break;
        }
        case OP_MV:
        {
            // the new name (byte 8 on) replaces the source's last component
            const uint8_t *src = cmd + 256, *name = cmd + 8;
            const uint8_t *sz = (const uint8_t *)memchr(src, 0, 256);
            const uint8_t *nz = (const uint8_t *)memchr(name, 0, 248);
            std::string from(sz ? std::string((const char *)src, sz - src) : std::string());
            std::string to = from;
            size_t slash = to.rfind('/');
            to.erase(slash == std::string::npos ? 0 : slash + 1);
            to += nz ? std::string((const char *)name, nz - name) : std::string();
            Path a, b;
            int r = sz && nz ? str_path(from, a) : FR_INVALID_NAME;
            if (r == FR_OK)
                r = str_path(to, b);
            if (r == FR_OK)
                r = rename_entry(a, b);
            error |= r != FR_OK;
            break;
        }
        case OP_MENU_RESET:
            // an emulator has no menu
            error = 1;
            break;
        case OP_STREAM:
            // MSU-1 is not emulated
            error = 1;
            break;
        case OP_TIME:
            // the FXPAK's clock: snes9x has none to set
        case OP_RESET:
        case OP_INFO:
        case OP_BOOT:
        case OP_POWER_CYCLE:
            break;
        default:
            error = 1;
            break;
    }

    // clear the WRAM cheats routine
    if (!error && (flags & FLAG_CLRX))
    {
        uint8_t rts = ASM_RTS;
        snescmd_writeblock(&rts, SNESCMD_WRAM_CHEATS, 1);
        mcu_sleep(16 * MS);
    }

    // boot a ROM: the frontend's Open ROM. The firmware loads whatever the
    // path names and does not report a failure; here a file that is missing
    // or does not load gives error 1. With ONLYRESET it only releases the
    // SNES from reset, and SKIPRESET keeps it in reset: snes9x cannot hold
    // the SNES in reset, so the load runs the game at once.
    if (op == OP_BOOT && !(flags & FLAG_ONLYRESET))
    {
        int r = cmd_path(256, 256, path);
        Entry e;
        std::filesystem::path host;
        if (r == FR_OK)
            r = path.empty() ? FR_INVALID_NAME : fr(sd.boot_file(path, e, host));
        if (r == FR_OK && (e.attr & AM_DIR))
            r = FR_NO_FILE;
        if (r != FR_OK || !frontend.load())
            error = 1;
        else
        {
            logf("BOOT %s", path_to_utf8(host).c_str());
            if (frontend_call(FE_BOOT, path_to_utf8(host)))
            {
                logf("BOOT: snes9x could not load it");
                error = 1;
            }
            else
                autosave_restart();
        }
        if (aborted)
            return;
    }

    uint8_t *r = rsp_begin();
    r[5] = (uint8_t)error;
    put_be(r + 252, total, 4);
    if (op == OP_INFO)
        info_fields(r);
    if (!(flags & FLAG_NORESP) && tx_wait(r, USB_BLOCK_SIZE, 0))
        return;
    tx_flush_now();

    switch (op)
    {
        case OP_GET:
            if (space == SPACE_FILE)
            {
                if (!file_open || !size)
                {
                    sd.close(0);
                    wait_for_close(file_open ? "GET of an empty file" : "GET of a file it could not open");
                    return;
                }
                legacy_file_out(0, size, bs);
                sd.close(0);
            }
            else if (space == SPACE_CFG)
            {
                if (tx_zeros(bs, 0))
                    return;
            }
            else
            {
                if (!size)
                {
                    wait_for_close("GET of 0 bytes");
                    return;
                }
                if (tx_mem(space, offset, size, 0) || tx_zeros((bs - size % bs) % bs, 0))
                    return;
            }
            tx_flush_now();
            break;
        case OP_VGET:
            if (error || !total)
            {
                wait_for_close(error ? "VGET of the file space" : "VGET of 0 bytes");
                return;
            }
            for (int i = 0; i < 8; i++)
            {
                if (vsize[i] && tx_mem(space, vaddr[i], vsize[i], 0))
                    return;
            }
            if (tx_zeros((bs - total % bs) % bs, 0))
                return;
            tx_flush_now();
            break;
        case OP_LS:
            legacy_ls(bs, error, path.empty());
            sd.close(1);
            break;
        case OP_PUT:
        {
            bool ok = file_open;
            uint32_t at = 0;
            int res = recv_data(size, bs, true, [&](const uint8_t *p, uint32_t n) {
                if (space == SPACE_FILE)
                {
                    if (ok)
                    {
                        uint32_t put = 0;
                        if (sd.write(0, at, p, n, put) != FR_OK || put != n)
                            ok = false;
                        sd_time(n);
                    }
                }
                else if (space == SPACE_SNES)
                    sram_writeblock(p, offset + at, (uint16_t)n);
                else if (space == SPACE_CMD)
                    snescmd_writeblock(p, (uint16_t)(offset + at), (uint16_t)n);
                at += n;
            });
            if (file_open)
                sd.close(0);
            if (res)
                return;
            break;
        }
        case OP_VPUT:
        {
            if (error)
            {
                wait_for_close("VPUT to the file space");
                return;
            }
            int i = 0;
            uint32_t at = 0;
            int res = recv_data(total, bs, true, [&](const uint8_t *p, uint32_t n) {
                while (n)
                {
                    while (i < 8 && at == vsize[i])
                    {
                        i++;
                        at = 0;
                    }
                    if (i == 8)
                        return;
                    uint32_t k = std::min(n, vsize[i] - at);
                    if (space == SPACE_CMD)
                        snescmd_writeblock(p, (uint16_t)(vaddr[i] + at), (uint16_t)k);
                    else
                        sram_writeblock(p, vaddr[i] + at, (uint16_t)k);
                    p += k;
                    n -= k;
                    at += k;
                }
            });
            if (res)
                return;
            break;
        }
        default:
            break;
    }

    // run the uploaded code through the exec hook
    if ((flags & FLAG_SETX) && !error)
        legacy_exe(offset, size);

    if (op == OP_RESET || op == OP_POWER_CYCLE)
    {
        // the firmware resets the SNES after the response. A power cycle
        // also restarts the FXPAK, which drops off USB: the connection closes.
        if (frontend.load() && game_active() && frontend_call(FE_RESET, std::string()))
            logf("RESET: snes9x did not take it");
        if (op == OP_POWER_CYCLE)
            host_disconnect("POWER_CYCLE");
    }
}

/* LS data: per entry a type byte (0 folder, 1 file) and the NUL-terminated
   name; 2 continues in the next block, $FF ends the listing. FatFs lists "."
   and ".." in every folder but the root. */
void Device::legacy_ls(uint32_t bs, bool error, bool root)
{
    using namespace sandbox_fs;
    std::vector<std::pair<uint8_t, std::string>> names;
    if (!error)
    {
        if (sd.in_use(1) && sd.is_dir(1))
        {
            const Entry *e;
            while (sd.dir_peek(1, e))
            {
                std::string name;
                // names the code page has no bytes for are left out
                if (utf8_to_cp1252(e->name, name))
                    names.push_back({(uint8_t)((e->attr & AM_DIR) ? 0 : 1), name});
                sd.dir_next(1);
            }
        }
    }
    if (!error && !root)
    {
        names.insert(names.begin(), {0, ".."});
        names.insert(names.begin(), {0, "."});
    }

    size_t i = 0;
    bool done = false;
    while (!done)
    {
        uint8_t *b = blk;
        memset(b, 0, bs);
        uint32_t at = 0;
        do
        {
            if (error || i == names.size())
            {
                b[at++] = 0xFF;
                done = true;
                break;
            }
            const std::string &name = names[i].second;
            if (at + 1 + name.size() + 1 <= bs)
            {
                b[at++] = names[i].first;
                memcpy(b + at, name.data(), name.size());
                at += (uint32_t)name.size() + 1;
                i++;
            }
            else if (at == 0)
                i++; // longer than a block: the firmware would loop forever
            else
            {
                b[at++] = 2;
                break;
            }
        } while (at < bs);
        if (tx_wait(b, bs, 0))
            return;
    }
    tx_flush_now();
}

/* GET of a file (handle 0): size bytes from offset, in blocks of bs */
void Device::legacy_file_out(uint32_t offset, uint32_t size, uint32_t bs)
{
    uint8_t buf[sandbox_fs::MAX_IO];
    uint32_t done = 0;
    while (done < size)
    {
        uint32_t want = std::min<uint32_t>(size - done, sizeof(buf)), got = 0;
        if (sd.read(0, offset + done, buf, want, got) != sandbox_fs::FR_OK || !got)
        {
            // the file shrank or failed underneath: the rest reads as zeros
            memset(buf, 0, want);
            got = want;
        }
        sd_time(got);
        if (tx_wait(buf, got, 0))
            return;
        done += got;
    }
    tx_zeros((bs - size % bs) % bs, 0);
}

/* usbint_handler_exe: copy code from cart memory at addr into the exec
   hook's CMD space, first byte last, ending with jmp ($FFEA) */
void Device::legacy_exe(uint32_t addr, uint32_t size)
{
    uint8_t z = 0;
    snescmd_writeblock(&z, FXPAK_CMD_EXE, 1);
    // one frame to leave the routine if it runs
    mcu_sleep(16 * MS);
    uint16_t at = FXPAK_CMD_EXE + 1;
    for (uint32_t i = 1; i < size; i++)
    {
        uint8_t v = sram_readbyte(addr + i);
        snescmd_writeblock(&v, at++, 1);
    }
    static const uint8_t jmp[3] = {0x6C, 0xEA, 0xFF};
    snescmd_writeblock(jmp, at, 3);
    uint8_t first = sram_readbyte(addr);
    snescmd_writeblock(&first, FXPAK_CMD_EXE, 1);
}

/* INFO: the firmware's fields (usbinterface.h) */
void Device::info_fields(uint8_t *r)
{
    // FPGA features and configuration switches: none
    std::string rom = MENU_FILENAME;
    if (game_active())
    {
        std::filesystem::path file = sandbox_fs::path_from_utf8(Memory.ROMFilename);
        std::string inside;
        if (!sd.path_inside(file, inside))
            inside = sandbox_fs::path_to_utf8(file.filename());
        if (!sandbox_fs::utf8_to_cp1252(inside, rom))
            rom = inside;
    }
    strncpy((char *)r + 16, rom.c_str(), 239);
    put_be(r + 256, FXPAK_FWVER, 4);
    strncpy((char *)r + 260, "snes9x " VERSION, 64);
    strncpy((char *)r + 324, FXPAK_DEVICE_NAME, 64);
}

/* INFO+EXT (usbext.c op_info_ext): the marker, then records (tag u8, len
   u8, payload) in two areas, 24-251 and 388-511; tag 0 ends an area. Only
   record $01, the extensions' capabilities and limits. A plain INFO has the
   current file name at byte 16. */
void Device::op_info_ext()
{
    uint8_t *b = rsp_begin();
    uint8_t *rec = b + 24;
    memcpy(b + 16, "USBA-EXT", 8);
    /* a record per value, each an unsigned big-endian integer: $01 ext_caps
       (u64; the high half is 0), $02 ext_version, $03 max_watchers,
       $04 max_regions */
    rec[0] = 0x01;
    rec[1] = 8;
    put_be(rec + 6, UX_CAPS, 4);
    rec += 10;
    rec[0] = 0x02; rec[1] = 1; rec[2] = UX_VERSION;
    rec += 3;
    rec[0] = 0x03; rec[1] = 1; rec[2] = UX_MAX_WATCHERS;
    rec += 3;
    rec[0] = 0x04; rec[1] = 2;
    put_be(rec + 2, UX_MAX_REGIONS, 2);
    put_be(b + 256, FXPAK_FWVER, 4);
    strncpy((char *)b + 260, "snes9x " VERSION, 64);
    strncpy((char *)b + 324, FXPAK_DEVICE_NAME, 64);
    rsp_send(UX_OK);
}

/* Queue a request for the frontend and wait for it, keeping the USB side
   going as the firmware's interrupt does while its main loop is busy. 0: it
   was done; 1: the frontend failed, or did not pick the request up in time
   (it may be in a modal dialog). */
int Device::frontend_call(FeKind kind, const std::string &path)
{
    const S9xFxpakFrontend *f = frontend.load();
    {
        std::lock_guard<std::mutex> l(fe_mutex);
        fe.state = FE_QUEUED;
        fe.kind = kind;
        fe.path = path;
        fe.ok = false;
    }
    if (f->wake)
        f->wake();
    ns_t start = wall_ns();
    for (;;)
    {
        {
            std::lock_guard<std::mutex> l(fe_mutex);
            if (fe.state == FE_DONE)
            {
                fe.state = FE_IDLE;
                return fe.ok ? 0 : 1;
            }
            if (fe.state == FE_QUEUED && (wall_ns() - start > FE_TAKE_TIMEOUT_NS || quit.load()))
            {
                fe.state = FE_IDLE;
                return 1;
            }
        }
        if (reset_requested)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        else
            mcu_sleep(1 * MS);
    }
}

/*****************************************************************************
 * usbext.c: file opcodes $10-$13 and the EXT flag
 *****************************************************************************/

void Device::op_stat()
{
    using namespace sandbox_fs;
    Path path;
    int r = cmd_path(256, 256, path);
    uint8_t *b = rsp_begin();
    if (r == UX_BAD_ARGUMENT)
    {
        rsp_send(UX_BAD_ARGUMENT);
        return;
    }
    sd_time(0);
    Entry e;
    if (r == FR_OK)
    {
        if (path.empty())
            e.attr = AM_DIR; // FatFs has no entry for the root folder
        else
            r = fr(sd.stat(path, e));
    }
    if (r == FR_OK && (cmd[6] & FLAG_EXT))
    {
        uint32_t cb, total, free_c;
        sd.free_space(cb, total, free_c);
        put_be(b + 16, cb, 4);
        put_be(b + 20, total, 4);
        put_be(b + 24, free_c, 4);
    }
    if (r == FR_OK)
    {
        put_be(b + 6, e.size, 4);
        put_be(b + 10, e.fdate, 2);
        put_be(b + 12, e.ftime, 2);
        b[14] = e.attr;
    }
    else
        memset(b + 6, 0, 22);
    rsp_send((uint8_t)r);
}

/* $10 CRC: sizes and CRC-32s of up to 16 files, with a resume point once
   UX_CRC_BUDGET bytes are hashed. sd2snes+'s layout (its filecrc.h), no key
   mode; bytes 252-255 are a length for the first path (0 = to its end). */
void Device::op_crc()
{
    using namespace sandbox_fs;
    uint8_t *b = rsp_begin();
    uint32_t off = get_be(cmd + 8, 4);
    // the register is zlib's before the final inversion
    uint32_t reg = off ? get_be(cmd + 12, 4) : 0xFFFFFFFFu;
    uint32_t length = get_be(cmd + 252, 4);
    uint32_t budget = UX_CRC_BUDGET, hashed = 0;
    const uint8_t *p = cmd + 256, *end = cmd + 512;
    int n = 0;

    while (n < UX_CRC_MAX)
    {
        const uint8_t *z = (const uint8_t *)memchr(p, 0, end - p);
        if (!z || z == p)
            break;
        if (n && !budget)
            break;
        uint8_t *e = b + 16 + 12 * n;
        uint8_t st = 1;
        Path path;
        uint32_t size = 0;
        if (*p == '/' && str_path(std::string((const char *)p, z - p), path) == FR_OK &&
            open_read(1, path, size) == FR_OK)
        {
            uint32_t stop = size;
            if (!n && length && off <= size && length < size - off)
                stop = off + length;
            st = off > size ? 2 : 0;
            uint8_t buf[MAX_IO];
            while (st == 0 && off < stop)
            {
                if (!budget)
                {
                    b[7] = 1;
                    put_be(b + 8, off, 4);
                    put_be(b + 12, reg, 4);
                    break;
                }
                uint32_t k = std::min<uint32_t>(std::min<uint32_t>(stop - off, sizeof(buf)), budget), got = 0;
                if (sd.read(1, off, buf, k, got) != FR_OK || got != k)
                    st = 2;
                reg = ~fxpak_crc32(~reg, buf, got);
                off += got;
                budget -= std::min(budget, got);
                hashed += got;
            }
            sd.close(1);
            if (b[7])
                break;
            if (st == 0)
            {
                put_be(e + 4, size, 4);
                put_be(e + 8, ~reg, 4);
            }
        }
        e[0] = st;
        n++;
        p = z + 1;
        // a resume offset and a length are the first path's alone
        off = 0;
        reg = 0xFFFFFFFFu;
    }
    sd_time(hashed);
    b[6] = (uint8_t)n;
    rsp_send(UX_OK);
}

void Device::op_truncate()
{
    using namespace sandbox_fs;
    Path path;
    int r = cmd_path(256, 256, path);
    uint32_t size = get_be(cmd + 252, 4);
    int status;

    if (r == UX_BAD_ARGUMENT)
        status = UX_BAD_ARGUMENT;
    else if (r != FR_OK)
        status = r;
    else
    {
        sd_time(0);
        // f_open(FA_WRITE): a folder gives FR_NO_FILE
        Entry e;
        uint32_t fsize = 0;
        r = path.empty() ? FR_NO_FILE : fr(sd.stat(path, e));
        if (r == FR_OK && (e.attr & AM_DIR))
            r = FR_NO_FILE;
        if (r == FR_OK)
            r = fr(sd.open_file(1, path, 0x02, fsize));
        if (r != FR_OK)
            status = r;
        else
        {
            status = size > fsize ? UX_BAD_ARGUMENT : fr(sd.truncate(1, size));
            r = fr(sd.close(1));
            if (status == UX_OK)
                status = r;
        }
    }
    rsp_begin();
    rsp_send((uint8_t)status);
}

void Device::op_setinfo()
{
    using namespace sandbox_fs;
    Path path;
    int r = cmd_path(256, 256, path);
    uint8_t flags = cmd[8], attr = cmd[13], mask = cmd[14];
    uint16_t fdate = (uint16_t)get_be(cmd + 9, 2), ftime = (uint16_t)get_be(cmd + 11, 2);

    if (r == UX_BAD_ARGUMENT || (flags & ~0x03) || (mask & ~(AM_RDO | AM_HID | AM_SYS | AM_ARC)))
        r = UX_BAD_ARGUMENT;
    else if (r == FR_OK)
    {
        sd_time(0);
        Entry e;
        if (path.empty())
            r = FR_INVALID_NAME;
        else if (!flags)
            r = fr(sd.stat(path, e)); // nothing to change: the entry must still exist
        else
            r = fr(sd.set_info(path, flags & 0x01, fdate, ftime, flags & 0x02, attr, mask));
    }
    rsp_begin();
    rsp_send((uint8_t)r);
}

/* GET+EXT: the legacy GET data phase, from an offset */
void Device::op_get_ext()
{
    using namespace sandbox_fs;
    Path path;
    int r = cmd_path(256, 256, path);
    uint32_t offset = get_be(cmd + UX_FILEOFF_AT, 4);
    uint32_t length = get_be(cmd + 252, 4);
    uint32_t bs = (cmd[6] & FLAG_64BDATA) ? 64 : USB_BLOCK_SIZE;
    uint32_t fsize = 0, n = 0;
    int status;
    bool open = false;

    if (r == UX_BAD_ARGUMENT)
        status = UX_BAD_ARGUMENT;
    else if (r != FR_OK)
        status = r;
    else
    {
        sd_time(0);
        if ((status = open_read(0, path, fsize)) == FR_OK)
        {
            open = true;
            if (offset > fsize)
                status = FR_INVALID_PARAMETER; /* as sd2snes+ */
            else
            {
                n = fsize - offset;
                if (length && length < n)
                    n = length;
            }
        }
    }
    uint8_t *b = rsp_begin();
    if (status != UX_OK || !n)
    {
        // no data phase
        if (open)
            sd.close(0);
        rsp_send((uint8_t)status);
        return;
    }
    put_be(b + 252, n, 4);
    if (!(cmd[6] & FLAG_NORESP))
        rsp_send(UX_OK);
    legacy_file_out(offset, n, bs);
    sd.close(0);
    tx_flush_now();
}

/* PUT+EXT: the response, then the data phase, written at the offset */
void Device::op_put_ext()
{
    using namespace sandbox_fs;
    Path path;
    int r = cmd_path(256, 256, path);
    uint32_t offset = get_be(cmd + UX_FILEOFF_AT, 4);
    uint32_t size = get_be(cmd + 252, 4);
    uint32_t bs = (cmd[6] & FLAG_64BDATA) ? 64 : USB_BLOCK_SIZE;
    int status;

    if (r == UX_BAD_ARGUMENT)
        status = UX_BAD_ARGUMENT;
    else if (r != FR_OK)
        status = r;
    else
    {
        sd_time(0);
        Entry e;
        r = path.empty() ? FR_DENIED : fr(sd.stat(path, e));
        if (r == FR_NO_FILE)
        {
            e.size = 0;
            r = FR_OK;
        }
        else if (r == FR_OK && (e.attr & AM_DIR))
            r = FR_DENIED;
        uint32_t fsize;
        if (r != FR_OK)
            status = r;
        else if (offset > e.size)
            status = FR_INVALID_PARAMETER; /* as sd2snes+ */
        else
            status = fr(sd.open_file(0, path, 0x0E, fsize));
    }
    uint8_t *b = rsp_begin();
    put_be(b + 252, size, 4);
    rsp_send((uint8_t)status);
    if (aborted)
        return;

    // after an error, or once a write fails (the card is full), the device
    // discards the rest
    bool ok = status == UX_OK;
    uint32_t at = offset;
    recv_data(size, bs, false, [&](const uint8_t *p, uint32_t n) {
        if (!ok)
            return;
        uint32_t put = 0;
        if (sd.write(0, at, p, n, put) != FR_OK || put != n)
            ok = false;
        at += put;
        sd_time(n);
    });
    if (status == UX_OK)
        sd.close(0);
}

void Device::op_mv_ext()
{
    using namespace sandbox_fs;
    Path src, dst;
    int rd = cmd_path(8, 244, dst), rs = cmd_path(256, 256, src);
    uint8_t flags = cmd[7];
    int r;

    if (rd == UX_BAD_ARGUMENT || rs == UX_BAD_ARGUMENT || (flags & ~0x01))
        r = UX_BAD_ARGUMENT;
    else if (rs != FR_OK)
        r = rs;
    else if (rd != FR_OK)
        r = rd;
    else
    {
        sd_time(0);
        Entry e;
        r = src.empty() ? FR_INVALID_NAME : fr(sd.stat(src, e));
        if (r == FR_OK && (flags & 0x01) && !dst.empty())
        {
            // replace: the source must exist before the destination goes
            Entry d;
            int x = fr(sd.stat(dst, d));
            if (x == FR_NO_FILE)
                x = FR_OK;
            else if (x == FR_OK)
            {
                if (d.attr & AM_DIR)
                    x = FR_EXIST;
                else if (d.attr & AM_RDO)
                    x = FR_DENIED;
                else if (!same_entry(src, dst))
                    x = fr(sd.remove(dst));
            }
            r = x;
        }
        if (r == FR_OK)
            r = rename_entry(src, dst);
    }
    rsp_begin();
    rsp_send((uint8_t)r);
}

/*****************************************************************************
 * usbext.c: $14 SRAM control
 *****************************************************************************/

void Device::op_sram()
{
    uint8_t mode = cmd[7];
    uint8_t status = UX_OK;

    if (mode > 3)
        status = UX_BAD_ARGUMENT;
    else if (mode < 3)
        autosave_override = (mode == 2) ? -1 : (int8_t)mode;
    else if (!game_active() || !sram_bytes())
        status = UX_NOT_AVAILABLE;
    else
    {
        // MSU-1 is not emulated: never BUSY
        save_srm();
        autosave_mark_saved();
    }
    uint8_t *b = rsp_begin();
    b[6] = (autosave_enabled() ? 0x01 : 0) | (autosave_override >= 0 ? 0x02 : 0);
    rsp_send(status);
}

/*****************************************************************************
 * usbext.c: watch sessions $15-$18
 *****************************************************************************/

/* records: written to the transmit ring as they are made; a record the host
   does not take for UX_STALL_NS ends the session */
void Device::rec_begin(uint8_t tag, uint8_t a, uint8_t b, uint8_t c)
{
    uint8_t h[4] = {tag, a, b, c};
    ux_tx_err = false;
    rec_len = 0;
    rec_put(h, 4);
}

void Device::rec_put(const uint8_t *p, uint32_t n)
{
    if (ux_tx_err)
        return;
    if (tx_wait(p, n, UX_STALL_NS))
        rec_fail();
    else
        rec_len += n;
}

void Device::rec_mem(uint8_t space, uint32_t addr, uint32_t n)
{
    if (ux_tx_err)
        return;
    if (tx_mem(space, addr, n, UX_STALL_NS))
        rec_fail();
    else
        rec_len += n;
}

/* pad to a multiple of B (packed records: no padding), and send */
void Device::rec_end()
{
    if (ux_tx_err)
        return;
    uint32_t pad = (ux_B - rec_len % ux_B) % ux_B;
    if (pad && tx_zeros(pad, UX_STALL_NS))
    {
        rec_fail();
        return;
    }
    tx_flush_now();
}

void Device::rec_fail()
{
    ux_tx_err = true;
    if (!aborted)
        logf("the host took no record for 1 s: the watch session ends");
    ux_end_session();
}

void Device::ux_end_session()
{
    if (ux_active)
        logf("watch session ended");
    ux_active = false;
    for (uint8_t i = 0; i < UX_MAX_WATCHERS; i++)
        latch_set(i, nullptr);
    ux_nw = 0;
}

void Device::op_watch()
{
    uint32_t W = cmd[7];
    uint32_t N = get_be(cmd + 8, 2);
    uint32_t head = 10 + UX_WATCHER_SIZE * W;
    uint32_t bs = (cmd[6] & FLAG_64BDATA) ? 64 : USB_BLOCK_SIZE;
    uint8_t status = UX_OK;

    if (cmd[5] != SPACE_SNES || W > UX_MAX_WATCHERS || N > UX_MAX_REGIONS)
        status = UX_BAD_ARGUMENT;
    bool ok = status == UX_OK;
    uint32_t pos = 0;
    if (ok)
    {
        // the entries in the command block
        uint32_t end = std::min<uint32_t>(head + 4 * N, USB_BLOCK_SIZE);
        if (end > head)
        {
            memcpy(ux_raw, cmd + head, end - head);
            pos = end - head;
        }
    }
    // the rest of the stream
    int res = recv_data(watch_data_len(cmd), bs, false, [&](const uint8_t *p, uint32_t n) {
        if (ok && pos < sizeof(ux_raw))
            memcpy(ux_raw + pos, p, std::min<uint32_t>(n, sizeof(ux_raw) - pos));
        pos += n;
    });
    if (res)
        return;

    if (status == UX_OK)
    {
        uint32_t sum = 0;
        for (uint32_t i = 0; i < N; i++)
            ux_reg[i] = get_be(ux_raw + 4 * i, 4);
        for (uint32_t i = 0; i < W; i++)
        {
            const uint8_t *e = cmd + 10 + UX_WATCHER_SIZE * i;
            ux_watcher *w = &ux_w[i];
            uint8_t k = e[4];
            w->b_space = e[0];
            w->b_addr = get_be(e + 1, 3);
            w->mask = k >= 8 ? 0xFF : (uint8_t)((1 << k) - 1);
            w->n = e[5];
            w->r_space = e[6];
            w->count = e[7];
            w->first = (uint16_t)sum;
            w->skipped = 0;
            w->total = 0;
            if (k > 8 || (w->n & ~w->mask))
                status = UX_BAD_ARGUMENT;
            // b is a region of size 1
            if (!reg_valid(1u << 24 | w->b_addr, w->b_space))
                status = UX_BAD_ARGUMENT;
            if (w->r_space != SPACE_SNES && w->r_space != SPACE_CMD)
                status = UX_BAD_ARGUMENT;
            sum += w->count;
            if (sum <= N)
            {
                for (uint32_t j = 0; j < w->count; j++)
                {
                    uint32_t r = ux_reg[w->first + j];
                    if (!reg_valid(r, w->r_space))
                        status = UX_BAD_ARGUMENT;
                    w->total += reg_size(r);
                }
            }
        }
        if (sum != N)
            status = UX_BAD_ARGUMENT;
    }

    rsp_begin();
    rsp_send(status);
    if (status != UX_OK || aborted)
        return;

    ux_nw = (uint8_t)W;
    ux_B = (cmd[6] & FLAG_EXT) ? 1 : (cmd[6] & FLAG_64BDATA) ? 64 : USB_BLOCK_SIZE;
    // the current value of b does not fire, even if it matches
    for (uint32_t i = 0; i < W; i++)
    {
        ux_w[i].last = read_b(&ux_w[i]);
        latch_set((uint8_t)i, &ux_w[i]);
    }
    sync();
    tx_last = vclock;
    ux_active = true;
    logf("watch session: %u watchers, %u regions, %s records", W, N, ux_B == 1 ? "packed" : "padded");
}

/* check a WATCH_GET / WATCH_PUT command's regions */
uint8_t Device::multi_check()
{
    uint8_t count = cmd[7], space = cmd[5];
    if (!count || count > multi_max(cmd) || (space != SPACE_SNES && space != SPACE_CMD))
        return UX_BAD_ARGUMENT;
    for (uint8_t i = 0; i < count; i++)
    {
        if (!reg_valid(get_be(cmd + 8 + 4 * i, 4), space))
            return UX_BAD_ARGUMENT;
    }
    return UX_OK;
}

void Device::op_watch_get()
{
    uint8_t status = multi_check();
    rec_begin(UX_REC_GET, status, 0, 0);
    if (status == UX_OK)
    {
        for (uint8_t i = 0; i < cmd[7]; i++)
        {
            uint32_t r = get_be(cmd + 8 + 4 * i, 4);
            rec_mem(cmd[5], reg_addr(r), reg_size(r));
        }
    }
    rec_end();
}

void Device::op_watch_put()
{
    uint8_t status = multi_check();
    uint32_t count = cmd[7];
    uint8_t space = cmd[5];
    bool ok = status == UX_OK;
    uint32_t idx = 0, off = 0, regs = ok ? count : 0;

    // write the data at the region cursor as it arrives
    auto put = [&](const uint8_t *p, uint32_t n) {
        while (n && idx < regs)
        {
            const uint8_t *e = cmd + 8 + 4 * idx;
            uint32_t size = e[0] ? e[0] : 256;
            uint32_t addr = get_be(e + 1, 3) + off;
            uint32_t k = std::min(size - off, n);
            if (space == SPACE_CMD)
                snescmd_writeblock(p, (uint16_t)addr, (uint16_t)k);
            else
                sram_writeblock(p, addr, (uint16_t)k);
            p += k;
            n -= k;
            off += k;
            if (off == size)
            {
                idx++;
                off = 0;
            }
        }
    };
    if (ok)
        put(cmd + 8 + 4 * count, cmd_block_size(cmd) - 8 - 4 * count);
    uint32_t D = (cmd[6] & FLAG_64BDATA) ? 64 : USB_BLOCK_SIZE;
    if (recv_data(put_data_len(cmd), D, false, put))
        return;
    rec_begin(UX_REC_PUT, status, 0, 0);
    rec_end();
}

void Device::ux_session_cmd()
{
    uint8_t op = cmd[4];
    switch (op)
    {
        case OP_WATCH_GET:
            op_watch_get();
            break;
        case OP_WATCH_PUT:
            op_watch_put();
            break;
        case OP_WATCH_END:
            rec_begin(UX_REC_END, 0, 0, 0);
            rec_end();
            ux_end_session();
            break;
        default:
            rec_begin(UX_REC_REJECTED, op, UX_REJECTED, 0);
            rec_end();
            break;
    }
}

void Device::ux_skip_add(ux_watcher *w, uint32_t n)
{
    uint32_t s = w->skipped + n;
    w->skipped = s > 255 ? 255 : (uint8_t)s;
    stats.skips += n;
}

/* values strictly between last and b, counting upward modulo 256, that
   match (v & mask) == n */
static uint32_t ux_passed(const ux_watcher *w, uint8_t last, uint8_t b)
{
    uint32_t d = (uint8_t)(b - last);
    uint32_t period = (uint32_t)w->mask + 1;
    // first step t >= 1 with ((last + t) & mask) == n
    uint32_t t0 = ((uint8_t)(w->n - last - 1) & w->mask) + 1;
    if (d < 1 + t0)
        return 0;
    return (d - 1 - t0) / period + 1;
}

void Device::ux_fire(uint8_t wid, uint8_t b)
{
    ux_watcher *w = &ux_w[wid];
    // the host is behind: what the device sent before is still not taken
    sync();
    if (!tx_idle() && vclock - tx_last >= UX_BEHIND_NS)
    {
        stats.host_behind++;
        ux_skip_add(w, 1);
        return;
    }
    stats.events++;
    rec_begin(UX_REC_EVENT, wid, b, w->skipped);
    w->skipped = 0;
    for (uint32_t j = 0; j < w->count && !ux_tx_err; j++)
    {
        uint32_t r = ux_reg[w->first + j];
        rec_mem(w->r_space, reg_addr(r), reg_size(r));
    }
    rec_end();
}

/* Starts (w) or stops (nullptr) sampling watcher wid's b every scanline. */
void Device::latch_set(uint8_t wid, const ux_watcher *w)
{
    BusGuard g;
    if (!g.held)
        return;
    watch_latch *l = &watch_latches[wid];
    bool was = l->used;
    if (w)
    {
        l->b_addr = w->b_addr;
        l->b_space = w->b_space;
        l->mask = w->mask;
        l->n = w->n;
        l->seen = w->last;
        l->pending = 0;
        l->extra = 0;
        l->used = 1;
    }
    else
        l->used = 0;
    if (was != (bool)l->used)
        watch_latch_count.fetch_add(l->used ? 1 : -1);
}

/* Takes watcher wid's latch, and reads b now, at once: every change of b is
   then either in what this returns or latched for the next call. Returns
   false if the latch is not in use. pending tells whether b changed to a
   matching value (the latest: pb, with extra more) since the last call. */
bool Device::latch_take(uint8_t wid, bool &pending, uint8_t &pb, uint8_t &extra, uint8_t &now)
{
    BusGuard g;
    if (!g.held)
        return false;
    watch_latch *l = &watch_latches[wid];
    if (!l->used)
        return false;
    pending = l->pending;
    pb = l->pending_b;
    extra = l->extra;
    l->pending = 0;
    l->extra = 0;
    now = latch_read(l->b_space, l->b_addr);
    l->seen = now;
    return true;
}

/* usbext_poll: one evaluation pass over the watchers, in index order. Watchers
   with the same b_addr share one read of b; it is read again only when
   UX_REREAD_NS of MCU time have passed since that read (after long events
   earlier in the pass), when b may have moved by more than one frame. First
   comes a change to a matching value that b held for less than a pass (see
   watch_latch). */
void Device::ux_poll()
{
    uint32_t cache_addr[UX_MAX_WATCHERS]; /* b_space << 24 | b_addr */
    ns_t cache_time[UX_MAX_WATCHERS];
    uint8_t cache_val[UX_MAX_WATCHERS];
    uint8_t cached = 0, j;

    for (uint8_t i = 0; i < ux_nw && ux_active && !aborted; i++)
    {
        ux_watcher *w = &ux_w[i];

        bool pending = false, latched;
        uint8_t pb = 0, extra = 0, now = 0;
        latched = latch_take(i, pending, pb, extra, now);
        if (pending)
        {
            ux_skip_add(w, ux_passed(w, w->last, pb) + extra);
            w->last = pb;
            if (now != pb)
                stats.latched++; // the pass would not have seen this change
            ux_fire(i, pb);
            if (!ux_active)
                return;
        }

        uint32_t key = (uint32_t)w->b_space << 24 | w->b_addr;
        for (j = 0; j < cached && cache_addr[j] != key; j++)
            ;
        sync();
        if (j == cached)
        {
            cache_addr[cached++] = key;
            cache_time[j] = vclock;
            cache_val[j] = read_b(w);
        }
        else if (vclock - cache_time[j] >= UX_REREAD_NS)
        {
            cache_time[j] = vclock;
            cache_val[j] = read_b(w);
        }
        // the latch's read of b is the newer one, and the one that the latch
        // continues from
        uint8_t b = latched ? now : cache_val[j];

        if (b == w->last)
            continue;
        ux_skip_add(w, ux_passed(w, w->last, b));
        w->last = b;
        if ((b & w->mask) == w->n)
            ux_fire(i, b);
    }
}

/*****************************************************************************
 * SD card
 *****************************************************************************/

bool Device::set_sd_root(const char *dir, const char *what, bool create, uint64_t capacity)
{
    std::string err;
    if (create)
    {
        std::error_code ec;
        std::filesystem::create_directories(sandbox_fs::path_from_utf8(dir), ec);
        if (ec)
            err = ec.message();
    }
    if (!err.empty() || !sd.init(dir, err))
    {
        logf("SD card: %s%s: %s; the device has no card", what, dir, err.c_str());
        return false;
    }
    sd.set_capacity(capacity);
    sd_folder_in_use = sandbox_fs::path_to_utf8(sd.root_path());
    logf("SD card: serving %s as a card of %llu MiB", sd_folder_in_use.c_str(),
         (unsigned long long)(capacity >> 20));
    return true;
}

/*****************************************************************************
 * main loop
 *****************************************************************************/

void Device::print_stats()
{
    static uint64_t last_in = 0, last_out = 0, last_ev = 0, last_sk = 0, last_rq = 0, last_la = 0, last_hb = 0;
    double secs = P.stats_interval_ns / 1e9;
    logf("stats: host->dev %.1f KB/s, dev->host %.1f KB/s, %.0f req/s, %.1f events/s (%.1f/s latched), %llu skipped (%llu host behind)",
         (stats.host_in - last_in) / secs / 1000, (stats.host_out - last_out) / secs / 1000,
         (stats.requests - last_rq) / secs, (stats.events - last_ev) / secs, (stats.latched - last_la) / secs,
         (unsigned long long)(stats.skips - last_sk), (unsigned long long)(stats.host_behind - last_hb));
    last_la = stats.latched;
    last_hb = stats.host_behind;
    last_in = stats.host_in;
    last_out = stats.host_out;
    last_ev = stats.events;
    last_sk = stats.skips;
    last_rq = stats.requests;
}

void Device::run()
{
#ifdef __APPLE__
    // a lower QoS lets macOS coalesce this thread's timers, oversleeping
    // pace() by most of a millisecond
    pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);
#endif
    vclock = wall_ns();
    bus_time = vclock;
    next_main_loop = vclock;
    next_reliable = vclock;
    next_stats = vclock + P.stats_interval_ns;

    while (!quit.load())
    {
        sync();
        usb_advance(vclock);
        check_connect();

        usb_service();
        check_connect();

        bool in_game = game_active();
        if (in_game)
        {
            spend(P.main_pass_ns);
            if (vclock >= next_reliable)
            {
                next_reliable = vclock + P.reliable_interval_ns;
                spend(P.reliable_ns);
            }
            if (vclock >= next_main_loop)
            {
                next_main_loop = vclock + P.main_loop_interval_ns;
                snes_main_loop();
            }
        }
        else
        {
            mcu_sleep(P.menu_pass_ns);
        }

        if (P.stats_interval_ns && wall_ns() >= next_stats)
        {
            next_stats = wall_ns() + P.stats_interval_ns;
            print_stats();
        }

        // Nothing to do until the host sends something, the bus moves a
        // packet, or (with watchers) the SNES runs on. The firmware polls in
        // a tight loop; the emulator changes memory at most once per
        // scanline, so 250 us is close enough.
        uint32_t need = cmd_len < USB_PKT ? USB_PKT - cmd_len : cmd_size - cmd_len;
        bool busy = rx.avail() >= need || (out_held && rx.space() >= USB_PKT) || reset_requested;
        if (!busy)
        {
            ns_t until_main = next_main_loop - wall_ns();
            ns_t wait = (ux_active && ux_nw) ? 250 * US : 5 * MS;
            if (in_game && until_main < wait)
                wait = std::max<ns_t>(until_main, 0);
            wait_io(wait, false);
        }
    }
}

void read_params()
{
    auto env_ns = [](const char *name, ns_t &v) {
        const char *s = getenv(name);
        if (s && *s)
            v = (ns_t)strtoll(s, nullptr, 10);
    };
    env_ns("SNES9X_FXPAK_READ_NS", P.read_byte_ns);
    env_ns("SNES9X_FXPAK_WRITE_NS", P.write_byte_ns);
    env_ns("SNES9X_FXPAK_SETUP_NS", P.access_setup_ns);
    env_ns("SNES9X_FXPAK_PASS_NS", P.main_pass_ns);
    env_ns("SNES9X_FXPAK_RELIABLE_NS", P.reliable_ns);
    env_ns("SNES9X_FXPAK_USB_IRQ_NS", P.usb_irq_ns);
    env_ns("SNES9X_FXPAK_USB_OUT_ALIGN_NS", P.usb_out_align_ns);
    env_ns("SNES9X_FXPAK_CMD_SETUP_NS", P.cmd_setup_ns);
    env_ns("SNES9X_FXPAK_CMD_NS", P.cmd_byte_ns);
    env_ns("SNES9X_FXPAK_SD_NS", P.sd_op_ns);
    env_ns("SNES9X_FXPAK_SD_BYTE_NS", P.sd_byte_ns);
    const char *h = getenv("SNES9X_FXPAK_HOOK_HOLDOFF_MS");
    if (h && *h)
        P.hook_holdoff_ns = (ns_t)strtoll(h, nullptr, 10) * MS;
    const char *s = getenv("SNES9X_FXPAK_USB_PACKETS_PER_MS");
    if (s && *s && atoi(s) > 0)
        P.usb_packet_ns = MS / atoi(s);
    s = getenv("SNES9X_FXPAK_AUTOSAVE");
    if (s && *s)
        P.autosave = atoi(s) != 0;
    s = getenv("SNES9X_FXPAK_QUIET");
    if (s && *s && atoi(s))
        P.log = false;
    s = getenv("SNES9X_FXPAK_STATS");
    if (s && *s && atoi(s) > 0)
        P.stats_interval_ns = (ns_t)atoi(s) * 1000 * MS;
}

/*****************************************************************************
 * NMI exec hook (cheat.v), emulator thread
 *
 * On an NMI with $2C00 != 0, the FPGA answers the vector fetch with $2C00
 * and sets exe_unlock, which maps the CMD space and gives the SNES full
 * access to FXPAK memory in banks $C0-$FF. The routine ends with
 * jmp ($FFEA); the FPGA sees that read of $00FFEA (outside an interrupt) and
 * locks everything again, and the CPU continues into the game's NMI handler.
 *
 * Here: $2A00-$2DFF is served from S9xGetPPU/S9xSetPPU (MAP_PPU blocks).
 * While the routine runs, banks $C0-$FF point at cart memory, and the block
 * $00F000-$00FFFF is switched to MAP_PPU so the read of $FFEA can be seen.
 *****************************************************************************/

const int EXE_BLOCK_VEC = 0x00F;
const int EXE_BLOCK_HI = 0xC00;
const int EXE_BLOCKS = 0x400;

uint8_t *exe_saved_map[EXE_BLOCKS + 1], *exe_saved_wmap[EXE_BLOCKS + 1];
uint8_t *exe_set_map[EXE_BLOCKS + 1], *exe_set_wmap[EXE_BLOCKS + 1];

void exe_swap(int i, int block, uint8_t *r, uint8_t *w)
{
    exe_saved_map[i] = Memory.Map[block];
    exe_saved_wmap[i] = Memory.WriteMap[block];
    Memory.Map[block] = exe_set_map[i] = r;
    Memory.WriteMap[block] = exe_set_wmap[i] = w;
}

/* only entries still holding what exe_enter put there are restored: a ROM
   load in between rebuilds the map */
void exe_unswap(int i, int block)
{
    if (Memory.Map[block] == exe_set_map[i])
        Memory.Map[block] = exe_saved_map[i];
    if (Memory.WriteMap[block] == exe_set_wmap[i])
        Memory.WriteMap[block] = exe_saved_wmap[i];
}

void exe_enter()
{
    for (int bank = 0xC0; bank <= 0xFF; bank++)
    {
        uint32_t len;
        uint8_t *r = cart_map(bank << 16, len, false);
        if (len < 0x10000)
            r = scratch_page(bank);
        uint8_t *w = cart_map(bank << 16, len, true);
        if (w && len < 0x10000)
            w = scratch_page(bank);
        for (int b = 0; b < 16; b++)
        {
            int block = (bank << 4) | b;
            exe_swap(block - EXE_BLOCK_HI, block, r, w ? w : (uint8_t *)CMemory::MAP_NONE);
        }
    }
    exe_swap(EXE_BLOCKS, EXE_BLOCK_VEC, (uint8_t *)CMemory::MAP_PPU, (uint8_t *)CMemory::MAP_PPU);
    exe_active = true;
}

void exe_exit()
{
    if (!exe_active)
        return;
    for (int i = 0; i < EXE_BLOCKS; i++)
        exe_unswap(i, EXE_BLOCK_HI + i);
    exe_unswap(EXE_BLOCKS, EXE_BLOCK_VEC);
    exe_active = false;
}

std::unique_ptr<Device> device;
std::thread device_thread;

} // namespace

/*****************************************************************************
 * interface
 *****************************************************************************/

void S9xFxpakInit(void)
{
    if (device)
        return;
    // the frontend's port, or SNES9X_FXPAK_PORT (0: off)
    long port = fxpak_port;
    const char *portstr = getenv("SNES9X_FXPAK_PORT");
    if (portstr && *portstr)
    {
        char *end;
        port = strtol(portstr, &end, 10);
        if (*end || port < 0 || port > 65535)
        {
            fprintf(stderr, "[fxpak] SNES9X_FXPAK_PORT=%s is not a port number; the device is off\n", portstr);
            return;
        }
    }
    if (port == 0)
        return;
    read_params();
#ifndef _WIN32
    // a host closing its connection must not kill the emulator
    signal(SIGPIPE, SIG_IGN);
#else
    // per-scanline pacing needs sleeps shorter than the default 15.6 ms tick
    timeBeginPeriod(1);
#endif
    device.reset(new Device((uint16_t)port));
    if (!device->listen_host())
    {
        device->close_all();
        device.reset();
        return;
    }
    // the SD card: the frontend's folder, or SNES9X_FXPAK_SD_ROOT (which
    // must exist), of the frontend's capacity or SNES9X_FXPAK_SD_MIB
    uint64_t mib = sd_card_mib ? sd_card_mib : S9X_FXPAK_SD_DEFAULT_MIB;
    const char *m = getenv("SNES9X_FXPAK_SD_MIB");
    if (m && *m && strtoull(m, nullptr, 10) > 0)
        mib = strtoull(m, nullptr, 10);
    mib = std::min<uint64_t>(mib, (uint64_t)0xFFFFFFFF * sandbox_fs::CLUSTER_BYTES >> 20);
    const char *root = getenv("SNES9X_FXPAK_SD_ROOT");
    if (root && *root)
        device->set_sd_root(root, "SNES9X_FXPAK_SD_ROOT=", false, mib << 20);
    else if (!sd_card_folder.empty())
        device->set_sd_root(sd_card_folder.c_str(), "card folder ", true, mib << 20);
    else
        logf("filesystem: off (no card folder; set SNES9X_FXPAK_SD_ROOT to a folder to serve it as the SD card)");
    logf("timing: %lld ns/byte read, %lld ns/byte write, %lld ns/access, USB %.2f MB/s",
         (long long)P.read_byte_ns, (long long)P.write_byte_ns, (long long)P.access_setup_ns,
         USB_PKT * 1e3 / P.usb_packet_ns);
    hook_enable_at = emu_ns + P.hook_holdoff_ns;
    S9xFxpakEnabled = true;
    quit.store(false);
    device_thread = std::thread([] { device->run(); });
    std::atexit(S9xFxpakDeinit);
}

void S9xFxpakSetSDCard(const char *folder, uint32 capacity_mib)
{
    sd_card_folder = folder ? folder : "";
    sd_card_mib = capacity_mib;
}

void S9xFxpakSetPort(uint16 port)
{
    fxpak_port = port;
}

const char *S9xFxpakSDFolder(void)
{
    if (!sd_folder_in_use.empty())
        return sd_folder_in_use.c_str();
    return sd_card_folder.c_str();
}

void S9xFxpakDeinit(void)
{
    if (!device)
        return;
    quit.store(true);
    if (device_thread.joinable())
        device_thread.join();
    device->close_all();
    device.reset();
    sd_folder_in_use.clear();
    S9xFxpakEnabled = false;
#ifdef _WIN32
    timeEndPeriod(1);
#endif
}

void S9xFxpakSetFrontend(const S9xFxpakFrontend *fe)
{
    frontend.store(fe);
}

void S9xFxpakPollSlow(void)
{
    const S9xFxpakFrontend *f = frontend.load();
    FeKind kind;
    std::string path;
    {
        std::lock_guard<std::mutex> l(fe_mutex);
        if (fe.state != FE_QUEUED || !f)
            return;
        fe.state = FE_TAKEN;
        kind = fe.kind;
        path = fe.path;
    }
    bool ok = true;
    {
        // the device thread is waiting; keep it off cart memory anyway
        std::lock_guard<std::mutex> g(bus);
        if (kind == FE_RESET)
            f->reset();
        else
            ok = f->open_rom(path.c_str());
    }
    std::lock_guard<std::mutex> l(fe_mutex);
    fe.ok = ok;
    fe.state = FE_DONE;
}

void S9xFxpakEnterMainLoopSlow(void)
{
    bus.lock();
}

void S9xFxpakLeaveMainLoopSlow(void)
{
    bus.unlock();
}

bool S9xFxpakGetPPUSlow(uint16 addr, uint8 &byte)
{
    if (addr >= 0xF000)
    {
        // $00F000-$00FFFF while in the exec hook: the game's ROM, and the
        // read of $FFEA by jmp ($FFEA) ends the hook. An NMI vector fetch
        // ends it too (a nested NMI, or a stale hook after loading a state).
        uint8_t *rom = exe_saved_map[EXE_BLOCKS];
        if (addr == 0xFFEA)
            exe_exit();
        byte = rom >= (uint8_t *)CMemory::MAP_LAST ? rom[addr] : OpenBus;
        return true;
    }
    if (addr >= FXPAK_CMD_START && addr < FXPAK_CMD_END && (exe_active || (map_reg & 0x02)))
    {
        byte = snescmd[addr & 0x3FF];
        return true;
    }
    return false;
}

bool S9xFxpakSetPPUSlow(uint16 addr, uint8 byte)
{
    if (addr >= 0xF000)
        return true; // ROM
    if (addr >= FXPAK_CMD_START && addr < FXPAK_CMD_END && (exe_active || (map_reg & 0x01)))
    {
        snescmd_store(addr, byte);
        // CMD $85 (temporarily kill the NMI hook): hooks off for 10 s
        if (addr == 0x2A00 && byte == 0x85)
            hook_enable_at = emu_ns + 10000.0 * MS;
        return true;
    }
    return false;
}

uint16 S9xFxpakNmiSlow(uint16 vector)
{
    if (exe_active || !exe_present || emu_ns < hook_enable_at)
        return vector;
    exe_enter();
    return FXPAK_CMD_EXE;
}

void S9xFxpakResetSlow(void)
{
    exe_exit();
    hook_enable_at = emu_ns + P.hook_holdoff_ns;
}

void S9xFxpakScanlineSlow(int32 master_cycles)
{
    // sample the watched bytes (see watch_latch); the emulator holds bus
    if (watch_latch_count.load(std::memory_order_relaxed))
    {
        for (uint8_t i = 0; i < UX_MAX_WATCHERS; i++)
        {
            watch_latch *l = &watch_latches[i];
            if (!l->used)
                continue;
            uint8_t b = latch_read(l->b_space, l->b_addr);
            if (b == l->seen)
                continue;
            l->seen = b;
            if ((b & l->mask) != l->n)
                continue;
            if (l->pending && l->extra < 255)
                l->extra++;
            l->pending = 1;
            l->pending_b = b;
        }
    }

    const double master_hz = Settings.PAL ? 21281370.0 : 21477272.0;
    emu_ns += master_cycles * 1e9 / master_hz;

    if (host_connected.load(std::memory_order_relaxed) && !Settings.TurboMode)
    {
        ns_t w = wall_ns();
        if (!emu_anchored)
        {
            emu_offset = w - (ns_t)emu_ns;
            emu_anchored = true;
        }
        ns_t target = (ns_t)emu_ns + emu_offset;
        if (target < w - EMU_BEHIND_NS)
        {
            // too far behind (a slow frame, a pause, the frame throttle): do
            // not try to catch up
            emu_offset = w - (ns_t)emu_ns;
        }
        else if (target > w + EMU_AHEAD_NS)
        {
            bus.unlock();
            std::this_thread::sleep_for(std::chrono::nanoseconds(target - w));
            bus.lock();
            return;
        }
    }
    else
        emu_anchored = false;

    if (bus_wanted.load(std::memory_order_acquire))
    {
        bus.unlock();
        while (bus_wanted.load(std::memory_order_acquire) && !quit.load(std::memory_order_relaxed))
            std::this_thread::yield();
        bus.lock();
    }
}

#endif
