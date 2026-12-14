/*****************************************************************************\
  Remex: snes9x as a Remex (Retro Memory Extensions) device, an emulated
  FXPAK. See remex.h and README.md.

  Structure

  The device runs on its own thread and keeps the firmware's structure: the
  protocol code (a close port of the firmware's remex.c) is written in the
  same blocking style, on top of the same two stream rings as cdcuser.c (512
  bytes in, 1024 bytes out) and the same 64-byte bulk endpoints.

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

#include "remex.h"

#ifdef REMEX_SUPPORT

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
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

bool S9xRemexEnabled = false;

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
   measured with the firmware's DWT cycle counters and from a host
   (sd2snes src/REMEX-FS-HANDOFF.md 8.3 and 8.4). The STM32F401 build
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

const ns_t STALL_NS = 1000 * MS;          /* REMEX_STALL_TICKS */

void logf(const char *fmt, ...)
{
    if (!P.log)
        return;
    va_list ap;
    va_start(ap, fmt);
    fprintf(stderr, "[remex] ");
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
   frontend's thread, which runs them in S9xRemexPoll. */
std::atomic<const S9xRemexFrontend *> frontend{nullptr};

/* the frontend's card folder and capacity (S9xRemexSetSDCard), and the
   folder in use once the device runs (UTF-8) */
std::string sd_card_folder;
uint32_t sd_card_mib = 0;
/* the frontend's port (S9xRemexSetPort); 0: off */
uint16_t remex_port = 0;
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
#define REMEX_CMD_START        (0x2A00)
#define REMEX_CMD_END          (0x2E00)
#define REMEX_CMD_EXE          (0x2C00)
#define REMEX_CMD_MAP          (0x2BB2)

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
    if (addr == REMEX_CMD_EXE)
        exe_present = v != 0;
    else if (addr == REMEX_CMD_MAP)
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

enum remex_status
{
    REMEX_OK = 0x00,
    REMEX_BAD_SEQ,
    REMEX_BAD_OPCODE,
    REMEX_BAD_LENGTH,
    REMEX_BAD_ARGUMENT,
    REMEX_BAD_ADDRESS,
    REMEX_ID_RANGE,
    REMEX_ID_IN_USE,
    REMEX_ID_NOT_FOUND,
    REMEX_SET_IN_USE,
    REMEX_NO_RESOURCES,
    REMEX_BUSY,
    REMEX_NOT_AVAILABLE,
    REMEX_IO_ERROR,
    REMEX_BAD_PATH,
    REMEX_DISK_FULL
};

#define REMEX_VERSION          (1)
#define REMEX_MAX_SETS         (32)
#define REMEX_MAX_WATCHERS     (16)
#define REMEX_REGION_POOL      (256)
#define REMEX_REQS_PER_SERVICE (8)
#define REMEX_FW_VERSION       (0x31554D45u) /* "EMU1" */

#define REMEX_OP_EXIT          (0x00)
#define REMEX_OP_HELLO         (0x01)
#define REMEX_OP_AUTOSAVE      (0x02)
#define REMEX_OP_SYNC_SRAM     (0x03)
#define REMEX_OP_INFO          (0x04)
#define REMEX_OP_RESET         (0x05)
#define REMEX_OP_MENU_RESET    (0x06)
#define REMEX_OP_BOOT          (0x07)
#define REMEX_OP_SET_DEFINE    (0x10)
#define REMEX_OP_SET_FREE      (0x11)
#define REMEX_OP_SET_CLEAR     (0x12)
#define REMEX_OP_READ          (0x20)
#define REMEX_OP_WRITE         (0x30)
#define REMEX_OP_WATCH_ADD     (0x40)
#define REMEX_OP_WATCH_REMOVE  (0x41)
#define REMEX_OP_WATCH_CLEAR   (0x42)
#define REMEX_OP_CMD_READ      (0x50)
#define REMEX_OP_CMD_WRITE     (0x51)
#define REMEX_OP_FS_INFO       (0x60)
#define REMEX_OP_FS_FREE       (0x61)
#define REMEX_OP_FS_STAT       (0x62)
#define REMEX_OP_FS_MKDIR      (0x63)
#define REMEX_OP_FS_REMOVE     (0x64)
#define REMEX_OP_FS_RENAME     (0x65)
#define REMEX_OP_FS_SETINFO    (0x66)
#define REMEX_OP_FS_CLOSE_ALL  (0x67)
#define REMEX_OP_FS_OPEN       (0x68)
#define REMEX_OP_FS_CLOSE      (0x69)
#define REMEX_OP_FS_READ       (0x6A)
#define REMEX_OP_FS_WRITE      (0x6B)
#define REMEX_OP_FS_TRUNC      (0x6C)
#define REMEX_OP_FS_CRC        (0x6D)
#define REMEX_OP_FS_OPENDIR    (0x6E)
#define REMEX_OP_FS_READDIR    (0x6F)
#define REMEX_OP_WATCH_EVENT   (0xC0)
#define REMEX_FEATURE_FS       (0x00000001u)
#define REMEX_FEATURE_INFO     (0x00000002u)
#define REMEX_FEATURE_RESET    (0x00000004u)
#define REMEX_FEATURE_MENU     (0x00000008u) /* never: an emulator has no menu */
#define REMEX_FEATURE_BOOT     (0x00000010u)
#define REMEX_DEVICE_NAME      "snes9x (emulated FXPAK)"
#define REMEX_FS_MAX_RECORD    (12 + 3 * 255)
#define REMEX_CHANNEL_OOB      (0x80)

#define USB_PKT             (64)
#define USB_BLOCK_SIZE      (512)

typedef uint32_t remex_region_t;

struct remex_set
{
    uint16_t start;
    uint8_t count;
    uint8_t refs;
    uint16_t total;
};

struct remex_watcher
{
    uint32_t b_addr;
    uint8_t used;
    uint8_t mask; // 2^k - 1; 0 for k = 0, which fires on every change of b
    uint8_t n;
    uint8_t set;
    uint8_t last; // b at the last evaluation (or at registration)
    uint8_t skipped; // matching frames skipped since the last event
};

/* The watched bytes, sampled by the emulator at the end of every scanline
   (S9xRemexScanline), so that a change the device thread's passes would miss
   still fires. The firmware evaluates its watchers in a tight loop and sees
   b hold a value for as little as one pass (tens of microseconds); the device
   thread here runs a pass about once a millisecond at best, and none while it
   is busy for longer (the main loop's SRAM checksum for auto-save takes about
   60 ms with 32 KiB of SRAM), so a value b held for less than that (as
   ALTTP's $12 = 0 between the end of a busy frame and the next NMI) went
   unseen. The device fires for a latched change at its next pass, as if the
   pass had seen it (its reads are then as late as that pass), then evaluates
   b as it is now. Changes to a matching value latched while one is pending
   count as skipped. Guarded by bus. */
struct remex_watch_latch
{
    uint32_t b_addr;
    uint8_t used;
    uint8_t mask;
    uint8_t n;
    uint8_t seen;      // b at the last scanline
    uint8_t pending;   // b changed to a matching value since the device took the latch
    uint8_t pending_b; // the latest such value
    uint8_t extra;     // further such changes since, which the device counts as skipped
};
remex_watch_latch watch_latches[REMEX_MAX_WATCHERS];
std::atomic<int> watch_latch_count{0};

/* the byte at FXPAK address addr now; the caller holds bus */
static uint8_t latch_read(uint32_t addr)
{
    uint32_t len;
    uint8_t *p = cart_map(addr & 0xFFFFFF, len, false);
    return p ? *p : 0;
}

inline uint32_t region_addr(remex_region_t r) { return r & 0xFFFFFF; }
inline uint16_t region_size(remex_region_t r) { uint16_t s = r >> 24; return s ? s : 256; }
inline remex_region_t region_decode(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
inline bool region_valid(remex_region_t r) { return region_addr(r) + region_size(r) <= 0x1000000; }

class Device
{
  public:
    explicit Device(uint16_t port) : port(port) {}

    bool listen_host();
    /* Serve the filesystem opcodes from this folder, a card of capacity
       bytes (0: the host volume's size). what names the folder's origin
       in messages; create makes the folder if it is missing. */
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
    bool stream = false;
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
    void save_srm();

    /* ---- usbinterface.c ---- */
    bool reset_requested = false;
    uint8_t cmd_buf[USB_BLOCK_SIZE];
    uint32_t cmd_len = 0;
    void check_connect();
    void reset_all();
    void legacy_service();
    void enter_remex(const uint8_t *nonce);

    /* ---- remex.c ---- */
    bool remex_active = false;
    bool remex_abort = false;
    bool remex_exit = false;
    uint8_t remex_expect_seq = 0;
    uint8_t remex_oob_seq = 0;
    uint8_t remex_watcher_count = 0;
    remex_region_t remex_pool[REMEX_REGION_POOL];
    uint16_t remex_pool_used = 0;
    remex_set remex_sets[REMEX_MAX_SETS];
    remex_watcher remex_watchers[REMEX_MAX_WATCHERS];
    uint8_t remex_buf[256];

    bool remex_should_stop();
    int remex_rx(uint8_t *dst, uint32_t n);
    int remex_skip(uint32_t n) { return remex_rx(nullptr, n); }
    int remex_tx(const uint8_t *src, uint32_t n);
    int remex_tx_header(uint8_t op, uint8_t seq, uint8_t status, uint16_t len);
    void remex_reply(uint8_t op, uint8_t seq, uint8_t status);
    void remex_reply_u8(uint8_t op, uint8_t seq, uint8_t status, uint8_t value);
    void remex_fail(uint8_t op, uint8_t seq, uint32_t remaining, uint8_t status);
    int remex_rx_fixed(uint8_t op, uint8_t seq, uint16_t len, uint8_t *dst, uint16_t want);
    int remex_tx_mem(uint32_t addr, uint32_t size);
    int remex_tx_regions(const remex_region_t *regions, uint8_t count);
    int remex_rx_region_write(uint32_t addr, uint16_t size);
    uint8_t remex_state_flags();
    void remex_send_hello(uint8_t seq, const uint8_t *nonce);
    void op_exit(uint8_t op, uint8_t seq, uint16_t len);
    void op_hello(uint8_t op, uint8_t seq, uint16_t len);
    void op_autosave(uint8_t op, uint8_t seq, uint16_t len);
    void op_sync_sram(uint8_t op, uint8_t seq, uint16_t len);
    void op_info(uint8_t op, uint8_t seq, uint16_t len);
    void op_reset(uint8_t op, uint8_t seq, uint16_t len);
    void op_boot(uint8_t op, uint8_t seq, uint16_t len);
    int frontend_call(FeKind kind, const std::string &path);
    void op_set_define(uint8_t op, uint8_t seq, uint16_t len);
    void remex_set_free(uint8_t id);
    void op_set_free(uint8_t op, uint8_t seq, uint16_t len);
    void op_set_clear(uint8_t op, uint8_t seq, uint16_t len);
    void op_read_set(uint8_t op, uint8_t seq, uint16_t len);
    void op_read_inline(uint8_t op, uint8_t seq, uint16_t len);
    void op_write_set(uint8_t op, uint8_t seq, uint16_t len);
    void op_write_inline(uint8_t op, uint8_t seq, uint16_t len);
    void op_cmd_read(uint8_t op, uint8_t seq, uint16_t len);
    void op_cmd_write(uint8_t op, uint8_t seq, uint16_t len);
    void op_watch_add(uint8_t op, uint8_t seq, uint16_t len);
    void remex_watch_remove(uint8_t wid);
    void op_watch_remove(uint8_t op, uint8_t seq, uint16_t len);
    void op_watch_clear(uint8_t op, uint8_t seq, uint16_t len);
    void remex_skip_add(remex_watcher *w, uint32_t n);
    bool remex_watch_fire(uint8_t wid, uint8_t b);
    void latch_set(uint8_t wid, const remex_watcher *w);
    bool latch_take(uint8_t wid, bool &pending, uint8_t &pb, uint8_t &extra, uint8_t &now);
    void remex_watch_pass();
    void remex_dispatch(uint8_t op, uint8_t seq, uint16_t len);
    void remex_reset();
    void remex_start(const uint8_t *nonce);
    void remex_service();

    /* ---- filesystem ($60-$6F, sandbox_fs) ---- */
    sandbox_fs::Fs sd;
    void op_fs(uint8_t op, uint8_t seq, uint16_t len);
    void remex_fs_result(uint8_t op, uint8_t seq, int r);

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

/*****************************************************************************
 * usbinterface.c
 *****************************************************************************/

void Device::reset_all()
{
    cmd_len = 0;
    remex_reset();
    // CDC_StreamMode(0): a packet in flight on the IN endpoint stays
    stream = false;
    rx.reset();
    tx.reset();
    tx_zlp = false;
    tx_flush = false;
    reset_requested = false;
    logf("reset");
    cdc_poll();
}

void Device::check_connect()
{
    if (reset_requested)
        reset_all();
    cdc_poll();
}

void Device::enter_remex(const uint8_t *nonce)
{
    // CDC_StreamMode(1) empties both rings
    stream = true;
    rx.reset();
    tx.reset();
    tx_zlp = false;
    tx_flush = false;
    remex_start(nonce);
}

/* Legacy mode: only the escape command is emulated. Other commands are
   answered with a legacy error response. */
void Device::legacy_service()
{
    cmd_len += rx_read(cmd_buf + cmd_len, USB_BLOCK_SIZE - cmd_len);
    if (cmd_len < USB_BLOCK_SIZE)
        return;
    cmd_len = 0;
    if (memcmp(cmd_buf, "USBA", 4) == 0 && cmd_buf[4] == 0x10)
    {
        uint8_t nonce[4];
        memcpy(nonce, cmd_buf + 8, 4);
        logf("escape: entering Remex");
        enter_remex(nonce);
        return;
    }
    logf("legacy command %02x (space %02x) is not emulated", cmd_buf[4], cmd_buf[5]);
    uint8_t resp[USB_BLOCK_SIZE] = {0};
    memcpy(resp, "USBA", 4);
    resp[4] = 0x0F; // USBINT_SERVER_OPCODE_RESPONSE
    resp[5] = 1;    // error
    remex_tx(resp, sizeof(resp));
    tx_flush_now();
    if (remex_abort)
    {
        remex_abort = false;
        reset_requested = true;
    }
}

/*****************************************************************************
 * remex.c, ported. Kept close to the firmware so the two can be compared.
 *****************************************************************************/

bool Device::remex_should_stop()
{
    if (reset_requested || quit.load())
        remex_abort = true;
    return remex_abort;
}

int Device::remex_rx(uint8_t *dst, uint32_t n)
{
    uint8_t scratch_buf[32];
    sync();
    ns_t last = vclock;
    while (n)
    {
        if (remex_should_stop())
            return -1;
        uint32_t got = rx_read(dst ? dst : scratch_buf, dst ? n : std::min<uint32_t>(n, sizeof(scratch_buf)));
        if (got)
        {
            if (dst)
                dst += got;
            n -= got;
            last = vclock;
            continue;
        }
        cdc_poll();
        if (vclock - last > STALL_NS)
        {
            logf("stall: host stopped sending in the middle of a request");
            remex_abort = true;
            return -1;
        }
        wait_io(1 * MS, true);
    }
    return 0;
}

int Device::remex_tx(const uint8_t *src, uint32_t n)
{
    sync();
    ns_t last = vclock;
    while (n)
    {
        if (remex_should_stop())
            return -1;
        uint32_t put = tx_write(src, n);
        if (put)
        {
            src += put;
            n -= put;
            last = vclock;
            continue;
        }
        cdc_poll();
        if (vclock - last > STALL_NS)
        {
            logf("stall: host stopped reading");
            remex_abort = true;
            return -1;
        }
        wait_io(1 * MS, true);
    }
    return 0;
}

int Device::remex_tx_header(uint8_t op, uint8_t seq, uint8_t status, uint16_t len)
{
    uint8_t hdr[5] = { op, seq, status, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8) };
    return remex_tx(hdr, sizeof(hdr));
}

void Device::remex_reply(uint8_t op, uint8_t seq, uint8_t status)
{
    remex_tx_header(op, seq, status, 0);
}

void Device::remex_reply_u8(uint8_t op, uint8_t seq, uint8_t status, uint8_t value)
{
    if (remex_tx_header(op, seq, status, 1))
        return;
    remex_tx(&value, 1);
}

void Device::remex_fail(uint8_t op, uint8_t seq, uint32_t remaining, uint8_t status)
{
    if (remex_skip(remaining))
        return;
    remex_reply(op, seq, status);
}

int Device::remex_rx_fixed(uint8_t op, uint8_t seq, uint16_t len, uint8_t *dst, uint16_t want)
{
    if (len != want)
    {
        remex_fail(op, seq, len, REMEX_BAD_LENGTH);
        return -1;
    }
    return remex_rx(dst, want);
}

/* send size bytes of FPGA memory at addr, read straight into the transmit
   ring */
int Device::remex_tx_mem(uint32_t addr, uint32_t size)
{
    sync();
    ns_t last = vclock;
    while (size)
    {
        if (remex_should_stop())
            return -1;
        uint32_t n;
        uint8_t *dst = tx_reserve(size, &n);
        if (n)
        {
            sram_readblock(dst, addr, (uint16_t)n);
            tx_commit(n);
            addr += n;
            size -= n;
            last = vclock;
            continue;
        }
        cdc_poll();
        if (vclock - last > STALL_NS)
        {
            logf("stall: host stopped reading");
            remex_abort = true;
            return -1;
        }
        wait_io(1 * MS, true);
    }
    return 0;
}

/* send the bytes of a list of regions */
int Device::remex_tx_regions(const remex_region_t *regions, uint8_t count)
{
    for (uint8_t i = 0; i < count; i++)
    {
        if (remex_tx_mem(region_addr(regions[i]), region_size(regions[i])))
            return -1;
    }
    return 0;
}

int Device::remex_rx_region_write(uint32_t addr, uint16_t size)
{
    while (size)
    {
        uint16_t chunk = size < sizeof(remex_buf) ? size : sizeof(remex_buf);
        if (remex_rx(remex_buf, chunk))
            return -1;
        sram_writeblock(remex_buf, addr, chunk);
        addr += chunk;
        size -= chunk;
    }
    return 0;
}

uint8_t Device::remex_state_flags()
{
    return (autosave_enabled() ? 0x01 : 0) | (autosave_override >= 0 ? 0x02 : 0);
}

void Device::remex_send_hello(uint8_t seq, const uint8_t *nonce)
{
    uint8_t p[20];
    uint32_t features = REMEX_FEATURE_INFO;
    if (sd.enabled())
        features |= REMEX_FEATURE_FS;
    if (frontend.load())
        features |= REMEX_FEATURE_RESET | (sd.enabled() ? REMEX_FEATURE_BOOT : 0);
    uint32_t fwver = REMEX_FW_VERSION;
    memcpy(p, nonce, 4);
    p[4] = REMEX_VERSION;
    p[5] = REMEX_MAX_SETS;
    p[6] = REMEX_MAX_WATCHERS;
    p[7] = remex_state_flags();
    p[8] = REMEX_REGION_POOL & 0xFF;
    p[9] = REMEX_REGION_POOL >> 8;
    p[10] = fwver & 0xFF;
    p[11] = (fwver >> 8) & 0xFF;
    p[12] = (fwver >> 16) & 0xFF;
    p[13] = (fwver >> 24) & 0xFF;
    p[14] = 0;
    p[15] = 0;
    p[16] = features & 0xFF;
    p[17] = (features >> 8) & 0xFF;
    p[18] = (features >> 16) & 0xFF;
    p[19] = (features >> 24) & 0xFF;
    if (remex_tx_header(REMEX_OP_HELLO, seq, REMEX_OK, sizeof(p)))
        return;
    remex_tx(p, sizeof(p));
}

void Device::op_exit(uint8_t op, uint8_t seq, uint16_t len)
{
    if (len)
    {
        remex_fail(op, seq, len, REMEX_BAD_LENGTH);
        return;
    }
    remex_reply(op, seq, REMEX_OK);
    tx_flush_now();
    sync();
    ns_t start = vclock;
    while (!tx_idle())
    {
        if (remex_should_stop())
            return;
        cdc_poll();
        if (vclock - start > STALL_NS)
            break;
        wait_io(1 * MS, true);
    }
    remex_exit = true;
}

void Device::op_hello(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t nonce[4];
    if (remex_rx_fixed(op, seq, len, nonce, 4))
        return;
    remex_send_hello(seq, nonce);
}

void Device::op_autosave(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t mode;
    if (remex_rx_fixed(op, seq, len, &mode, 1))
        return;
    if (mode > 2)
    {
        remex_reply(op, seq, REMEX_BAD_ARGUMENT);
        return;
    }
    autosave_override = (mode == 2) ? -1 : (int8_t)mode;
    remex_reply_u8(op, seq, REMEX_OK, remex_state_flags());
}

void Device::op_sync_sram(uint8_t op, uint8_t seq, uint16_t len)
{
    if (len)
    {
        remex_fail(op, seq, len, REMEX_BAD_LENGTH);
        return;
    }
    if (!game_active() || !sram_bytes())
    {
        remex_reply(op, seq, REMEX_NOT_AVAILABLE);
        return;
    }
    // MSU-1 is not emulated: never BUSY
    save_srm();
    autosave_mark_saved();
    remex_reply(op, seq, REMEX_OK);
}

void Device::op_set_define(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t hdr[2];
    if (len < 2)
    {
        remex_fail(op, seq, len, REMEX_BAD_LENGTH);
        return;
    }
    if (remex_rx(hdr, 2))
        return;
    uint8_t id = hdr[0];
    uint8_t count = hdr[1];
    uint16_t remaining = len - 2;

    if (remaining != 4 * (uint16_t)count) { remex_fail(op, seq, remaining, REMEX_BAD_LENGTH); return; }
    if (id >= REMEX_MAX_SETS)                { remex_fail(op, seq, remaining, REMEX_ID_RANGE); return; }
    if (remex_sets[id].count)                { remex_fail(op, seq, remaining, REMEX_ID_IN_USE); return; }
    if (count == 0)                       { remex_fail(op, seq, remaining, REMEX_BAD_ARGUMENT); return; }
    if (remex_pool_used + count > REMEX_REGION_POOL) { remex_fail(op, seq, remaining, REMEX_NO_RESOURCES); return; }

    uint32_t total = 0;
    bool bad = false;
    for (uint8_t i = 0; i < count; i++)
    {
        uint8_t raw[4];
        if (remex_rx(raw, 4))
            return;
        remex_region_t r = region_decode(raw);
        if (!region_valid(r))
            bad = true;
        remex_pool[remex_pool_used + i] = r;
        total += region_size(r);
    }
    if (bad)
    {
        remex_reply(op, seq, REMEX_BAD_ADDRESS);
        return;
    }

    remex_sets[id].start = remex_pool_used;
    remex_sets[id].count = count;
    remex_sets[id].refs = 0;
    remex_sets[id].total = total;
    remex_pool_used += count;

    if (remex_tx_header(op, seq, REMEX_OK, 2))
        return;
    uint8_t t[2] = { (uint8_t)(total & 0xFF), (uint8_t)(total >> 8) };
    remex_tx(t, 2);
}

void Device::remex_set_free(uint8_t id)
{
    remex_set *set = &remex_sets[id];
    uint16_t start = set->start;
    uint8_t count = set->count;
    memmove(&remex_pool[start], &remex_pool[start + count], (remex_pool_used - start - count) * sizeof(remex_region_t));
    remex_pool_used -= count;
    for (uint8_t i = 0; i < REMEX_MAX_SETS; i++)
    {
        if (remex_sets[i].count && remex_sets[i].start > start)
            remex_sets[i].start -= count;
    }
    set->count = 0;
    set->total = 0;
    set->refs = 0;
}

void Device::op_set_free(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t id;
    if (remex_rx_fixed(op, seq, len, &id, 1))
        return;
    if (id >= REMEX_MAX_SETS)  { remex_reply(op, seq, REMEX_ID_RANGE); return; }
    if (!remex_sets[id].count) { remex_reply(op, seq, REMEX_ID_NOT_FOUND); return; }
    if (remex_sets[id].refs)   { remex_reply(op, seq, REMEX_SET_IN_USE); return; }
    remex_set_free(id);
    remex_reply(op, seq, REMEX_OK);
}

void Device::op_set_clear(uint8_t op, uint8_t seq, uint16_t len)
{
    if (len)
    {
        remex_fail(op, seq, len, REMEX_BAD_LENGTH);
        return;
    }
    for (uint8_t i = 0; i < REMEX_MAX_SETS; i++)
    {
        if (remex_sets[i].count && remex_sets[i].refs)
        {
            remex_reply(op, seq, REMEX_SET_IN_USE);
            return;
        }
    }
    memset(remex_sets, 0, sizeof(remex_sets));
    remex_pool_used = 0;
    remex_reply(op, seq, REMEX_OK);
}

void Device::op_read_set(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t id;
    if (remex_rx_fixed(op, seq, len, &id, 1))
        return;
    if (id >= REMEX_MAX_SETS)  { remex_reply(op, seq, REMEX_ID_RANGE); return; }
    if (!remex_sets[id].count) { remex_reply(op, seq, REMEX_ID_NOT_FOUND); return; }
    remex_set *set = &remex_sets[id];
    if (remex_tx_header(op, seq, REMEX_OK, set->total))
        return;
    remex_tx_regions(&remex_pool[set->start], set->count);
}

void Device::op_read_inline(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t count = op & 0x0F;
    uint8_t raw[4 * 15];
    remex_region_t regions[15];
    uint32_t total = 0;
    bool bad = false;

    if (remex_rx_fixed(op, seq, len, raw, 4 * count))
        return;
    for (uint8_t i = 0; i < count; i++)
    {
        regions[i] = region_decode(&raw[4 * i]);
        if (!region_valid(regions[i]))
            bad = true;
        total += region_size(regions[i]);
    }
    if (bad)
    {
        remex_reply(op, seq, REMEX_BAD_ADDRESS);
        return;
    }
    if (remex_tx_header(op, seq, REMEX_OK, total))
        return;
    remex_tx_regions(regions, count);
}

void Device::op_write_set(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t id;
    if (len < 1)
    {
        remex_fail(op, seq, len, REMEX_BAD_LENGTH);
        return;
    }
    if (remex_rx(&id, 1))
        return;
    uint16_t remaining = len - 1;
    if (id >= REMEX_MAX_SETS)              { remex_fail(op, seq, remaining, REMEX_ID_RANGE); return; }
    if (!remex_sets[id].count)             { remex_fail(op, seq, remaining, REMEX_ID_NOT_FOUND); return; }
    if (remaining != remex_sets[id].total) { remex_fail(op, seq, remaining, REMEX_BAD_LENGTH); return; }

    remex_set *set = &remex_sets[id];
    for (uint8_t i = 0; i < set->count; i++)
    {
        remex_region_t r = remex_pool[set->start + i];
        if (remex_rx_region_write(region_addr(r), region_size(r)))
            return;
    }
    remex_reply(op, seq, REMEX_OK);
}

void Device::op_write_inline(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t count = op & 0x0F;
    uint32_t remaining = len;

    for (uint8_t i = 0; i < count; i++)
    {
        uint8_t raw[4];
        if (remaining < 4) { remex_fail(op, seq, remaining, REMEX_BAD_LENGTH); return; }
        if (remex_rx(raw, 4))
            return;
        remaining -= 4;
        remex_region_t r = region_decode(raw);
        uint16_t size = region_size(r);
        if (remaining < size)  { remex_fail(op, seq, remaining, REMEX_BAD_LENGTH); return; }
        if (!region_valid(r))  { remex_fail(op, seq, remaining, REMEX_BAD_ADDRESS); return; }
        if (remex_rx_region_write(region_addr(r), size))
            return;
        remaining -= size;
    }
    if (remaining)
    {
        remex_fail(op, seq, remaining, REMEX_BAD_LENGTH);
        return;
    }
    remex_reply(op, seq, REMEX_OK);
}

void Device::op_cmd_read(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t p[4];
    if (remex_rx_fixed(op, seq, len, p, 4))
        return;
    uint16_t addr = p[0] | ((uint16_t)p[1] << 8);
    uint16_t size = p[2] | ((uint16_t)p[3] << 8);
    if (size == 0) { remex_reply(op, seq, REMEX_BAD_ARGUMENT); return; }
    if (addr < REMEX_CMD_START || (uint32_t)addr + size > REMEX_CMD_END)
    {
        remex_reply(op, seq, REMEX_BAD_ADDRESS);
        return;
    }
    if (remex_tx_header(op, seq, REMEX_OK, size))
        return;
    while (size)
    {
        uint16_t chunk = std::min<uint16_t>(size, sizeof(remex_buf));
        snescmd_readblock(remex_buf, addr, chunk);
        if (remex_tx(remex_buf, chunk))
            return;
        addr += chunk;
        size -= chunk;
    }
}

/* $2C00 is written last, so the exec hook is armed only once the whole
   request has been written */
void Device::op_cmd_write(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t p[2];
    if (len < 3)
    {
        remex_fail(op, seq, len, REMEX_BAD_LENGTH);
        return;
    }
    if (remex_rx(p, 2))
        return;
    uint16_t addr = p[0] | ((uint16_t)p[1] << 8);
    uint16_t size = len - 2;
    if (addr < REMEX_CMD_START || (uint32_t)addr + size > REMEX_CMD_END)
    {
        remex_fail(op, seq, size, REMEX_BAD_ADDRESS);
        return;
    }

    int exe = -1;
    while (size)
    {
        uint16_t chunk = std::min<uint16_t>(size, sizeof(remex_buf));
        if (remex_rx(remex_buf, chunk))
            return;
        if (addr <= REMEX_CMD_EXE && REMEX_CMD_EXE < addr + chunk)
        {
            uint16_t at = REMEX_CMD_EXE - addr;
            exe = remex_buf[at];
            if (at)
                snescmd_writeblock(remex_buf, addr, at);
            if (at + 1 < chunk)
                snescmd_writeblock(remex_buf + at + 1, REMEX_CMD_EXE + 1, chunk - at - 1);
        }
        else
            snescmd_writeblock(remex_buf, addr, chunk);
        addr += chunk;
        size -= chunk;
    }
    if (exe >= 0)
    {
        uint8_t b = (uint8_t)exe;
        snescmd_writeblock(&b, REMEX_CMD_EXE, 1);
    }
    remex_reply(op, seq, REMEX_OK);
}

void Device::op_watch_add(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t p[7];
    if (remex_rx_fixed(op, seq, len, p, 7))
        return;
    uint8_t wid = p[0];
    uint32_t b_addr = (uint32_t)p[1] | ((uint32_t)p[2] << 8) | ((uint32_t)p[3] << 16);
    uint8_t k = p[4];
    uint8_t n = p[5];
    uint8_t set = p[6];

    if (wid >= REMEX_MAX_WATCHERS || set >= REMEX_MAX_SETS) { remex_reply(op, seq, REMEX_ID_RANGE); return; }
    if (remex_watchers[wid].used)                         { remex_reply(op, seq, REMEX_ID_IN_USE); return; }
    if (!remex_sets[set].count)                           { remex_reply(op, seq, REMEX_ID_NOT_FOUND); return; }
    if (k > 8 || (uint16_t)n >= (1u << k))              { remex_reply(op, seq, REMEX_BAD_ARGUMENT); return; }

    remex_watcher *w = &remex_watchers[wid];
    w->b_addr = b_addr;
    w->mask = (uint8_t)((1u << k) - 1);
    w->n = n;
    w->set = set;
    w->skipped = 0;
    // the current value of b does not fire, even if it matches
    w->last = sram_readbyte(b_addr);
    w->used = 1;
    latch_set(wid, w);
    remex_sets[set].refs++;
    remex_watcher_count++;
    remex_reply(op, seq, REMEX_OK);
}

void Device::remex_watch_remove(uint8_t wid)
{
    remex_watcher *w = &remex_watchers[wid];
    remex_sets[w->set].refs--;
    w->used = 0;
    remex_watcher_count--;
    latch_set(wid, nullptr);
}

/* Starts (w) or stops (nullptr) sampling watcher wid's b every scanline. */
void Device::latch_set(uint8_t wid, const remex_watcher *w)
{
    BusGuard g;
    if (!g.held)
        return;
    remex_watch_latch *l = &watch_latches[wid];
    bool was = l->used;
    if (w)
    {
        l->b_addr = w->b_addr;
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
    remex_watch_latch *l = &watch_latches[wid];
    if (!l->used)
        return false;
    pending = l->pending;
    pb = l->pending_b;
    extra = l->extra;
    l->pending = 0;
    l->extra = 0;
    now = latch_read(l->b_addr);
    l->seen = now;
    return true;
}

void Device::op_watch_remove(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t wid;
    if (remex_rx_fixed(op, seq, len, &wid, 1))
        return;
    if (wid >= REMEX_MAX_WATCHERS) { remex_reply(op, seq, REMEX_ID_RANGE); return; }
    if (!remex_watchers[wid].used) { remex_reply(op, seq, REMEX_ID_NOT_FOUND); return; }
    remex_watch_remove(wid);
    remex_reply(op, seq, REMEX_OK);
}

void Device::op_watch_clear(uint8_t op, uint8_t seq, uint16_t len)
{
    if (len)
    {
        remex_fail(op, seq, len, REMEX_BAD_LENGTH);
        return;
    }
    for (uint8_t i = 0; i < REMEX_MAX_WATCHERS; i++)
    {
        if (remex_watchers[i].used)
            remex_watch_remove(i);
    }
    remex_reply(op, seq, REMEX_OK);
}

void Device::remex_skip_add(remex_watcher *w, uint32_t n)
{
    uint32_t s = w->skipped + n;
    w->skipped = s > 255 ? 255 : s;
    stats.skips += n;
}

/* Fire watcher wid for b: send an event, or count a skip if the host is
   behind. Returns true if an event was sent. */
bool Device::remex_watch_fire(uint8_t wid, uint8_t b)
{
    remex_watcher *w = &remex_watchers[wid];
    remex_set *set = &remex_sets[w->set];

    // skip rather than block when the host is behind
    if (tx.space() < tx.size / 2)
    {
        stats.host_behind++;
        remex_skip_add(w, 1);
        return false;
    }
    stats.events++;
    if (remex_tx_header(REMEX_OP_WATCH_EVENT, remex_oob_seq++, REMEX_OK, 3 + set->total))
        return true;
    uint8_t p[3] = { wid, b, w->skipped };
    w->skipped = 0;
    if (remex_tx(p, 3))
        return true;
    remex_tx_regions(&remex_pool[set->start], set->count);
    return true;
}

/* How many values strictly between last and b, counting upward modulo 256,
   match (v & mask) == n: the matching frames b passed over, if it counts
   frames. */
static uint32_t remex_watch_passed(const remex_watcher *w, uint8_t last, uint8_t b)
{
    uint32_t d = (uint8_t)(b - last);
    uint32_t period = (uint32_t)w->mask + 1;
    // first step t >= 1 with ((last + t) & mask) == n
    uint32_t t0 = ((uint8_t)(w->n - last - 1) & w->mask) + 1;
    if (d < 1 + t0)
        return 0;
    return (d - 1 - t0) / period + 1;
}

/* Watchers sharing a b_addr share one read of b per pass; b is read again
   only once this long has passed since, so that a frame may have been missed
   (REMEX_WATCH_REREAD_MS). */
const ns_t WATCH_REREAD_NS = 16 * MS;

/* One evaluation pass over all watchers, in ascending wid order. Watchers
   with the same b_addr share one read of b. It is read again only when
   WATCH_REREAD_NS of MCU time have passed since the read (after long events
   earlier in the pass), when b may have moved by more than one frame. */
void Device::remex_watch_pass()
{
    uint32_t cache_addr[REMEX_MAX_WATCHERS];
    ns_t cache_time[REMEX_MAX_WATCHERS];
    uint8_t cache_val[REMEX_MAX_WATCHERS];
    uint8_t cached = 0;
    uint8_t i, j;

    if (!remex_watcher_count)
        return;

    for (i = 0; i < REMEX_MAX_WATCHERS && !remex_abort; i++)
    {
        remex_watcher *w = &remex_watchers[i];
        if (!w->used)
            continue;

        // first a change to a matching value that b held for less than a
        // pass (see remex_watch_latch), then b as it is now:
        bool pending = false, latched;
        uint8_t pb = 0, extra = 0, now = 0;
        latched = latch_take(i, pending, pb, extra, now);
        if (pending)
        {
            remex_skip_add(w, remex_watch_passed(w, w->last, pb) + extra);
            w->last = pb;
            if (now != pb)
                stats.latched++; // the pass would not have seen this change
            remex_watch_fire(i, pb);
        }

        for (j = 0; j < cached && cache_addr[j] != w->b_addr; j++)
            ;
        sync();
        if (j == cached)
        {
            cache_addr[cached++] = w->b_addr;
            cache_time[j] = vclock;
            cache_val[j] = sram_readbyte(w->b_addr);
        }
        else if (vclock - cache_time[j] >= WATCH_REREAD_NS)
        {
            cache_time[j] = vclock;
            cache_val[j] = sram_readbyte(w->b_addr);
        }
        // the latch's read of b is the newer one, and the one that the latch
        // continues from:
        uint8_t b = latched ? now : cache_val[j];

        if (b == w->last)
            continue;
        remex_skip_add(w, remex_watch_passed(w, w->last, b));
        w->last = b;
        if ((b & w->mask) == w->n)
            remex_watch_fire(i, b);
    }
}

void Device::remex_dispatch(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t rop = op & ~REMEX_CHANNEL_OOB;
    stats.requests++;

    if (seq != remex_expect_seq)
    {
        uint8_t expected = remex_expect_seq;
        remex_expect_seq = seq + 1;
        if (remex_skip(len))
            return;
        remex_reply_u8(rop, seq, REMEX_BAD_SEQ, expected);
        return;
    }
    remex_expect_seq = seq + 1;

    if (!(op & REMEX_CHANNEL_OOB))
    {
        switch (op)
        {
            case REMEX_OP_EXIT:         op_exit(op, seq, len); return;
            case REMEX_OP_HELLO:        op_hello(op, seq, len); return;
            case REMEX_OP_AUTOSAVE:     op_autosave(op, seq, len); return;
            case REMEX_OP_SYNC_SRAM:    op_sync_sram(op, seq, len); return;
            case REMEX_OP_INFO:         op_info(op, seq, len); return;
            case REMEX_OP_RESET:        op_reset(op, seq, len); return;
            case REMEX_OP_MENU_RESET:   remex_fail(op, seq, len, REMEX_NOT_AVAILABLE); return;
            case REMEX_OP_BOOT:         op_boot(op, seq, len); return;
            case REMEX_OP_SET_DEFINE:   op_set_define(op, seq, len); return;
            case REMEX_OP_SET_FREE:     op_set_free(op, seq, len); return;
            case REMEX_OP_SET_CLEAR:    op_set_clear(op, seq, len); return;
            case REMEX_OP_WATCH_ADD:    op_watch_add(op, seq, len); return;
            case REMEX_OP_WATCH_REMOVE: op_watch_remove(op, seq, len); return;
            case REMEX_OP_WATCH_CLEAR:  op_watch_clear(op, seq, len); return;
            case REMEX_OP_CMD_READ:     op_cmd_read(op, seq, len); return;
            case REMEX_OP_CMD_WRITE:    op_cmd_write(op, seq, len); return;
            default: break;
        }
        if (op >= REMEX_OP_FS_INFO && op <= REMEX_OP_FS_READDIR)
        {
            op_fs(op, seq, len);
            return;
        }
        if ((op & 0xF0) == REMEX_OP_READ)
        {
            if (op == REMEX_OP_READ) op_read_set(op, seq, len);
            else op_read_inline(op, seq, len);
            return;
        }
        if ((op & 0xF0) == REMEX_OP_WRITE)
        {
            if (op == REMEX_OP_WRITE) op_write_set(op, seq, len);
            else op_write_inline(op, seq, len);
            return;
        }
    }
    remex_fail(rop, seq, len, REMEX_BAD_OPCODE);
}

void Device::remex_reset()
{
    if (remex_active)
        logf("Remex session ended");
    remex_active = false;
    remex_abort = false;
    remex_exit = false;
    remex_expect_seq = 0;
    remex_oob_seq = 0;
    remex_pool_used = 0;
    remex_watcher_count = 0;
    memset(remex_sets, 0, sizeof(remex_sets));
    for (uint8_t i = 0; i < REMEX_MAX_WATCHERS; i++)
    {
        if (remex_watchers[i].used)
            latch_set(i, nullptr);
    }
    memset(remex_watchers, 0, sizeof(remex_watchers));
    // open files are closed, keeping what was written to them
    sd.close_all();
    autosave_override = -1;
}

void Device::remex_start(const uint8_t *nonce)
{
    uint8_t n[4];
    memcpy(n, nonce, 4);
    remex_reset();
    remex_active = true;
    remex_send_hello(0xFF, n);
    tx_flush_now();
    if (remex_abort)
        reset_requested = true;
}

void Device::remex_service()
{
    uint8_t hdr[4];

    if (!remex_active)
        return;

    cdc_poll();
    remex_watch_pass();
    // while a game runs, at most one filesystem request per pass, so SD
    // access does not hold up the game loop
    bool fs_done = false;
    for (int i = 0; i < REMEX_REQS_PER_SERVICE && !remex_abort && !remex_exit; i++)
    {
        if (rx.avail() < sizeof(hdr))
        {
            cdc_poll();
            if (rx.avail() < sizeof(hdr))
                break;
        }
        uint8_t next = rx.buf[rx.tail & (rx.size - 1)];
        bool fs_op = next > REMEX_OP_FS_INFO && next <= REMEX_OP_FS_READDIR;
        if (fs_op && fs_done && game_active())
            break;
        fs_done |= fs_op;
        rx_read(hdr, sizeof(hdr));
        remex_dispatch(hdr[0], hdr[1], hdr[2] | ((uint16_t)hdr[3] << 8));
        if (!remex_abort && !remex_exit)
            remex_watch_pass();
    }
    tx_flush_now();

    if (remex_abort || remex_exit)
        reset_requested = true;
}

/*****************************************************************************
 * filesystem opcodes $60-$6F (REMEX.md section 10), on sandbox_fs
 *
 * The request's payload is received whole (at most 64 KiB) and then parsed;
 * the checks then run in the order of section 10.1: length, availability,
 * IDs, paths, other arguments.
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
        logf("filesystem: %s%s: %s; the filesystem is off", what, dir, err.c_str());
        return false;
    }
    sd.set_capacity(capacity);
    sd_folder_in_use = sandbox_fs::path_to_utf8(sd.root_path());
    logf("filesystem: serving %s as an SD card of %llu MiB", sd_folder_in_use.c_str(),
         (unsigned long long)(capacity >> 20));
    return true;
}

/* zlib's crc32(crc, buf, len) */
static uint32_t remex_crc32(uint32_t crc, const uint8_t *p, size_t n)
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

/* A request's payload, read field by field. */
struct FsReq
{
    const uint8_t *p;
    uint32_t n;
    bool bad = false;

    bool take(uint32_t k) { if (bad || n < k) { bad = true; return false; } return true; }
    uint8_t u8() { if (!take(1)) return 0; n--; return *p++; }
    uint16_t u16() { if (!take(2)) return 0; uint16_t v = p[0] | (p[1] << 8); p += 2; n -= 2; return v; }
    uint32_t u32()
    {
        if (!take(4)) return 0;
        uint32_t v = p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
        p += 4; n -= 4;
        return v;
    }
    /* path_len u16, then the bytes */
    void path(const uint8_t *&s, uint16_t &len)
    {
        len = u16();
        if (!take(len)) return;
        s = p;
        p += len; n -= len;
    }
    bool end() const { return !bad && n == 0; }
};

static void put16(uint8_t *b, uint16_t v) { b[0] = v & 0xFF; b[1] = v >> 8; }
static void put32(uint8_t *b, uint32_t v) { b[0] = v & 0xFF; b[1] = (v >> 8) & 0xFF; b[2] = (v >> 16) & 0xFF; b[3] = v >> 24; }

static void put_entry(std::vector<uint8_t> &out, const sandbox_fs::Entry &e)
{
    size_t at = out.size();
    out.resize(at + 12);
    put32(&out[at], e.size);
    put16(&out[at + 4], e.fdate);
    put16(&out[at + 6], e.ftime);
    out[at + 8] = e.attr;
    out[at + 9] = 0; // an emulated device has no 8.3 names
    put16(&out[at + 10], (uint16_t)e.name.size());
    out.insert(out.end(), e.name.begin(), e.name.end());
}

void Device::remex_fs_result(uint8_t op, uint8_t seq, int r)
{
    if (r == sandbox_fs::FR_OK)
        remex_reply(op, seq, REMEX_OK);
    else if (r == sandbox_fs::RES_BAD_PATH)
        remex_reply(op, seq, REMEX_BAD_PATH);
    else
        remex_reply_u8(op, seq, REMEX_IO_ERROR, (uint8_t)r);
}

/*****************************************************************************
 * console control and device information ($04-$07, REMEX.md sections 15 and
 * 14.2). An emulator has no menu: $06 is not offered.
 *****************************************************************************/

void Device::op_info(uint8_t op, uint8_t seq, uint16_t len)
{
    if (len)
    {
        remex_fail(op, seq, len, REMEX_BAD_LENGTH);
        return;
    }
    bool loaded = game_active();
    std::string rom;
    if (loaded)
    {
        std::filesystem::path file = sandbox_fs::path_from_utf8(Memory.ROMFilename);
        if (!sd.path_inside(file, rom))
            rom = sandbox_fs::path_to_utf8(file.filename());
    }
    std::string version = "snes9x " VERSION;
    std::string name = REMEX_DEVICE_NAME;
    std::vector<uint8_t> p(10);
    put32(&p[0], REMEX_FW_VERSION);
    put16(&p[4], 0); // FPGA features
    put16(&p[6], 0); // config
    p[8] = loaded ? 0x01 : 0;
    p[9] = 0;
    p.push_back((uint8_t)version.size());
    p.insert(p.end(), version.begin(), version.end());
    p.push_back((uint8_t)name.size());
    p.insert(p.end(), name.begin(), name.end());
    p.push_back(rom.size() & 0xFF);
    p.push_back((rom.size() >> 8) & 0xFF);
    p.insert(p.end(), rom.begin(), rom.end());
    if (!remex_tx_header(op, seq, REMEX_OK, (uint16_t)p.size()))
        remex_tx(p.data(), (uint32_t)p.size());
}

/* Queue a request for the frontend and wait for it, keeping the USB side
   going as the firmware's interrupt does while its main loop is busy.
   REMEX_OK, REMEX_IO_ERROR (the frontend failed), or REMEX_BUSY (it did not
   pick the request up in time). */
int Device::frontend_call(FeKind kind, const std::string &path)
{
    const S9xRemexFrontend *f = frontend.load();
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
                return fe.ok ? REMEX_OK : REMEX_IO_ERROR;
            }
            if (fe.state == FE_QUEUED && (wall_ns() - start > FE_TAKE_TIMEOUT_NS || quit.load()))
            {
                fe.state = FE_IDLE;
                return REMEX_BUSY;
            }
        }
        if (reset_requested)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        else
            mcu_sleep(1 * MS);
    }
}

void Device::op_reset(uint8_t op, uint8_t seq, uint16_t len)
{
    if (len)
    {
        remex_fail(op, seq, len, REMEX_BAD_LENGTH);
        return;
    }
    if (!frontend.load() || !game_active())
    {
        remex_reply(op, seq, REMEX_NOT_AVAILABLE);
        return;
    }
    // done before the response, so requests after it see the reset console
    int st = frontend_call(FE_RESET, std::string());
    logf("$05 reset%s", st == REMEX_OK ? "" : ": the frontend did not take it");
    remex_reply(op, seq, st == REMEX_OK ? REMEX_OK : REMEX_BUSY);
}

void Device::op_boot(uint8_t op, uint8_t seq, uint16_t len)
{
    using namespace sandbox_fs;

    if (!frontend.load() || !sd.enabled())
    {
        remex_fail(op, seq, len, REMEX_NOT_AVAILABLE);
        return;
    }
    std::vector<uint8_t> pl(len);
    if (len && remex_rx(pl.data(), len))
        return;
    FsReq q{pl.data(), len};
    uint8_t flags = q.u8();
    const uint8_t *path = nullptr;
    uint16_t plen = 0;
    q.path(path, plen);
    if (!q.end())
    {
        remex_reply(op, seq, REMEX_BAD_LENGTH);
        return;
    }
    Path comps;
    if (!check_path(path, plen, comps) || comps.empty())
    {
        remex_reply(op, seq, REMEX_BAD_PATH);
        return;
    }
    if (flags)
    {
        remex_reply(op, seq, REMEX_BAD_ARGUMENT);
        return;
    }
    Entry e;
    std::filesystem::path host;
    int r = sd.boot_file(comps, e, host);
    // as the firmware: a folder or a name without an extension, then the
    // open (FR_NO_FILE, FR_LOCKED), then an empty file
    if ((r == FR_OK || r == FR_LOCKED) && ((e.attr & AM_DIR) || comps.back().find('.') == std::string::npos))
    {
        remex_reply(op, seq, REMEX_BAD_ARGUMENT);
        return;
    }
    if (r != FR_OK)
    {
        remex_fs_result(op, seq, r);
        return;
    }
    if (!e.size)
    {
        remex_reply(op, seq, REMEX_BAD_ARGUMENT);
        return;
    }
    logf("$07 boot %s", path_to_utf8(host).c_str());
    int st = frontend_call(FE_BOOT, path_to_utf8(host));
    if (st == REMEX_IO_ERROR)
    {
        logf("$07 boot: the emulator could not load it");
        remex_reply_u8(op, seq, REMEX_IO_ERROR, FR_INT_ERR);
        return;
    }
    // a new game: the auto-save state starts again
    diffcount = samecount = didnotsave = sram_offset = 0;
    sram_crc = sram_crc_old = 0;
    remex_reply(op, seq, st);
}

void Device::op_fs(uint8_t op, uint8_t seq, uint16_t len)
{
    using namespace sandbox_fs;

    if (!sd.enabled())
    {
        remex_fail(op, seq, len, REMEX_NOT_AVAILABLE);
        return;
    }
    std::vector<uint8_t> pl(len);
    if (len && remex_rx(pl.data(), len))
        return;
    FsReq q{pl.data(), len};

    uint8_t id = 0, flags = 0, mode = 0, attr = 0, mask = 0;
    uint16_t fdate = 0, ftime = 0, count = 0, plen = 0, plen2 = 0;
    uint32_t off = 0, size = 0, crc_in = 0;
    const uint8_t *path = nullptr, *path2 = nullptr, *data = nullptr;
    uint32_t data_len = 0;
    switch (op)
    {
        case REMEX_OP_FS_INFO: case REMEX_OP_FS_FREE: case REMEX_OP_FS_CLOSE_ALL: break;
        case REMEX_OP_FS_STAT: case REMEX_OP_FS_REMOVE: q.path(path, plen); break;
        case REMEX_OP_FS_MKDIR: flags = q.u8(); q.path(path, plen); break;
        case REMEX_OP_FS_RENAME: flags = q.u8(); q.path(path, plen); q.path(path2, plen2); break;
        case REMEX_OP_FS_SETINFO:
            flags = q.u8(); fdate = q.u16(); ftime = q.u16(); attr = q.u8(); mask = q.u8(); q.path(path, plen);
            break;
        case REMEX_OP_FS_OPEN: id = q.u8(); mode = q.u8(); q.path(path, plen); break;
        case REMEX_OP_FS_CLOSE: id = q.u8(); break;
        case REMEX_OP_FS_READ: id = q.u8(); off = q.u32(); count = q.u16(); break;
        case REMEX_OP_FS_WRITE:
            id = q.u8(); flags = q.u8(); off = q.u32();
            data = q.p; data_len = q.n; q.n = 0;
            if (data_len < 1 || data_len > MAX_IO)
                q.bad = true;
            break;
        case REMEX_OP_FS_TRUNC: id = q.u8(); size = q.u32(); break;
        case REMEX_OP_FS_CRC: id = q.u8(); off = q.u32(); size = q.u32(); crc_in = q.u32(); break;
        case REMEX_OP_FS_OPENDIR: id = q.u8(); q.path(path, plen); break;
        case REMEX_OP_FS_READDIR: id = q.u8(); count = q.u16(); break;
    }
    if (!q.end())
    {
        remex_reply(op, seq, REMEX_BAD_LENGTH);
        return;
    }
    // MSU-1 is not emulated: never BUSY; the card is always there

    if (op != REMEX_OP_FS_INFO && op != REMEX_OP_FS_CLOSE_ALL && P.sd_op_ns)
        mcu_sleep(P.sd_op_ns);

    // handles: existing ones, and new ones for $68/$6E
    auto file_handle = [&](uint8_t access) -> int {
        if (id >= MAX_HANDLES) return REMEX_ID_RANGE;
        if (!sd.in_use(id)) return REMEX_ID_NOT_FOUND;
        if (sd.is_dir(id) || !(sd.mode(id) & access)) return REMEX_BAD_ARGUMENT;
        return REMEX_OK;
    };
    auto new_handle = [&](bool dir) -> int {
        if (id >= MAX_HANDLES) return REMEX_ID_RANGE;
        if (sd.in_use(id)) return REMEX_ID_IN_USE;
        if (sd.open_count(dir) >= (dir ? MAX_DIRS : MAX_FILES)) return REMEX_NO_RESOURCES;
        return REMEX_OK;
    };
    Path comps, comps2;
    auto check = [&](const uint8_t *p, uint16_t n, Path &out, bool root_ok) {
        return check_path(p, n, out) && (root_ok || !out.empty());
    };
    int st;

    switch (op)
    {
        case REMEX_OP_FS_INFO:
        {
            uint8_t b[12];
            b[0] = MAX_HANDLES;
            b[1] = MAX_FILES;
            b[2] = MAX_DIRS;
            b[3] = 0x01; // card mounted; never MSU-1
            put16(b + 4, sandbox_fs::MAX_PATH_CHARS);
            put16(b + 6, MAX_IO);
            put32(b + 8, MAX_CRC);
            if (!remex_tx_header(op, seq, REMEX_OK, sizeof(b)))
                remex_tx(b, sizeof(b));
            return;
        }
        case REMEX_OP_FS_FREE:
        {
            uint32_t cb, total, free_c;
            sd.free_space(cb, total, free_c);
            uint8_t b[12];
            put32(b, cb);
            put32(b + 4, total);
            put32(b + 8, free_c);
            if (!remex_tx_header(op, seq, REMEX_OK, sizeof(b)))
                remex_tx(b, sizeof(b));
            return;
        }
        case REMEX_OP_FS_STAT:
        {
            if (!check(path, plen, comps, true)) { remex_reply(op, seq, REMEX_BAD_PATH); return; }
            Entry e;
            int r = sd.stat(comps, e);
            if (r != FR_OK) { remex_fs_result(op, seq, r); return; }
            std::vector<uint8_t> out;
            put_entry(out, e);
            if (!remex_tx_header(op, seq, REMEX_OK, (uint16_t)out.size()))
                remex_tx(out.data(), (uint32_t)out.size());
            return;
        }
        case REMEX_OP_FS_MKDIR:
            if (!check(path, plen, comps, false)) { remex_reply(op, seq, REMEX_BAD_PATH); return; }
            if (flags & ~3) { remex_reply(op, seq, REMEX_BAD_ARGUMENT); return; }
            remex_fs_result(op, seq, sd.mkdir(comps, flags & 1, flags & 2));
            return;
        case REMEX_OP_FS_REMOVE:
            if (!check(path, plen, comps, false)) { remex_reply(op, seq, REMEX_BAD_PATH); return; }
            remex_fs_result(op, seq, sd.remove(comps));
            return;
        case REMEX_OP_FS_RENAME:
        {
            if (!check(path, plen, comps, false) || !check(path2, plen2, comps2, false))
            {
                remex_reply(op, seq, REMEX_BAD_PATH);
                return;
            }
            if (flags & ~1) { remex_reply(op, seq, REMEX_BAD_ARGUMENT); return; }
            // into itself or one of its own subfolders
            bool inside = comps2.size() > comps.size();
            for (size_t i = 0; inside && i < comps.size(); i++)
                inside = name_equal(comps[i], comps2[i]);
            if (inside) { remex_reply(op, seq, REMEX_BAD_PATH); return; }
            remex_fs_result(op, seq, sd.rename(comps, comps2, flags & 1));
            return;
        }
        case REMEX_OP_FS_SETINFO:
            if (!check(path, plen, comps, false)) { remex_reply(op, seq, REMEX_BAD_PATH); return; }
            if ((flags & ~3) || (mask & ~(AM_RDO | AM_HID | AM_SYS | AM_ARC)))
            {
                remex_reply(op, seq, REMEX_BAD_ARGUMENT);
                return;
            }
            remex_fs_result(op, seq, sd.set_info(comps, flags & 1, fdate, ftime, flags & 2, attr, mask));
            return;
        case REMEX_OP_FS_CLOSE_ALL:
            sd.close_all();
            remex_reply(op, seq, REMEX_OK);
            return;
        case REMEX_OP_FS_OPEN:
        {
            if ((st = new_handle(false))) { remex_reply(op, seq, st); return; }
            if (!check(path, plen, comps, false)) { remex_reply(op, seq, REMEX_BAD_PATH); return; }
            uint8_t disp = (mode >> 2) & 3;
            if ((mode & 0xF0) || !(mode & 3) || (disp && !(mode & 2)))
            {
                remex_reply(op, seq, REMEX_BAD_ARGUMENT);
                return;
            }
            uint32_t fsize;
            int r = sd.open_file(id, comps, mode, fsize);
            if (r != FR_OK) { remex_fs_result(op, seq, r); return; }
            uint8_t b[4];
            put32(b, fsize);
            if (!remex_tx_header(op, seq, REMEX_OK, 4))
                remex_tx(b, 4);
            return;
        }
        case REMEX_OP_FS_CLOSE:
            if (id >= MAX_HANDLES) { remex_reply(op, seq, REMEX_ID_RANGE); return; }
            if (!sd.in_use(id)) { remex_reply(op, seq, REMEX_ID_NOT_FOUND); return; }
            remex_fs_result(op, seq, sd.close(id));
            return;
        case REMEX_OP_FS_READ:
        {
            if ((st = file_handle(1))) { remex_reply(op, seq, st); return; }
            if (count == 0 || count > MAX_IO) { remex_reply(op, seq, REMEX_BAD_ARGUMENT); return; }
            uint8_t buf[MAX_IO];
            uint32_t got;
            int r = sd.read(id, off, buf, count, got);
            if (r != FR_OK) { remex_fs_result(op, seq, r); return; }
            if (P.sd_byte_ns && got)
                mcu_sleep(got * P.sd_byte_ns);
            if (!remex_tx_header(op, seq, REMEX_OK, (uint16_t)got) && got)
                remex_tx(buf, got);
            return;
        }
        case REMEX_OP_FS_WRITE:
        {
            if ((st = file_handle(2))) { remex_reply(op, seq, st); return; }
            if ((flags & ~1) || off > sd.file_size(id) || (uint64_t)off + data_len > 0xFFFFFFFFu)
            {
                remex_reply(op, seq, REMEX_BAD_ARGUMENT);
                return;
            }
            uint32_t put;
            int r = sd.write(id, off, data, data_len, put);
            if (P.sd_byte_ns && put)
                mcu_sleep(put * P.sd_byte_ns);
            if (r == RES_DISK_FULL)
            {
                uint8_t b[2];
                put16(b, (uint16_t)put);
                if (!remex_tx_header(op, seq, REMEX_DISK_FULL, 2))
                    remex_tx(b, 2);
                return;
            }
            if (r == FR_OK && (flags & 1))
                r = sd.flush(id);
            remex_fs_result(op, seq, r);
            return;
        }
        case REMEX_OP_FS_TRUNC:
            if ((st = file_handle(2))) { remex_reply(op, seq, st); return; }
            if (size > sd.file_size(id)) { remex_reply(op, seq, REMEX_BAD_ARGUMENT); return; }
            remex_fs_result(op, seq, sd.truncate(id, size));
            return;
        case REMEX_OP_FS_CRC:
        {
            if ((st = file_handle(1))) { remex_reply(op, seq, st); return; }
            if (size > MAX_CRC || (uint64_t)off + size > sd.file_size(id))
            {
                remex_reply(op, seq, REMEX_BAD_ARGUMENT);
                return;
            }
            uint32_t crc = crc_in;
            uint8_t buf[MAX_IO];
            for (uint32_t done = 0; done < size;)
            {
                uint32_t got;
                int r = sd.read(id, off + done, buf, std::min<uint32_t>(size - done, MAX_IO), got);
                if (r == FR_OK && !got)
                    r = FR_DISK_ERR; // the file shrank underneath us
                if (r != FR_OK) { remex_fs_result(op, seq, r); return; }
                crc = remex_crc32(crc, buf, got);
                done += got;
            }
            if (P.sd_byte_ns && size)
                mcu_sleep(size * P.sd_byte_ns);
            uint8_t b[4];
            put32(b, crc);
            if (!remex_tx_header(op, seq, REMEX_OK, 4))
                remex_tx(b, 4);
            return;
        }
        case REMEX_OP_FS_OPENDIR:
            if ((st = new_handle(true))) { remex_reply(op, seq, st); return; }
            if (!check(path, plen, comps, true)) { remex_reply(op, seq, REMEX_BAD_PATH); return; }
            remex_fs_result(op, seq, sd.open_dir(id, comps));
            return;
        case REMEX_OP_FS_READDIR:
        {
            if (id >= MAX_HANDLES) { remex_reply(op, seq, REMEX_ID_RANGE); return; }
            if (!sd.in_use(id)) { remex_reply(op, seq, REMEX_ID_NOT_FOUND); return; }
            if (!sd.is_dir(id) || count < 1 + REMEX_FS_MAX_RECORD)
            {
                remex_reply(op, seq, REMEX_BAD_ARGUMENT);
                return;
            }
            std::vector<uint8_t> out(1, 0);
            const Entry *e;
            while (out[0] < 255 && sd.dir_peek(id, e) && out.size() + 12 + e->name.size() <= count)
            {
                put_entry(out, *e);
                out[0]++;
                sd.dir_next(id);
            }
            if (!remex_tx_header(op, seq, REMEX_OK, (uint16_t)out.size()))
                remex_tx(out.data(), (uint32_t)out.size());
            return;
        }
    }
    remex_reply(op, seq, REMEX_BAD_OPCODE);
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

        if (remex_active)
            remex_service();
        else
            legacy_service();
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
        bool busy = rx.avail() >= 4 || (out_held && rx.space() >= USB_PKT) || reset_requested;
        if (!busy)
        {
            ns_t until_main = next_main_loop - wall_ns();
            ns_t wait = (remex_active && remex_watcher_count) ? 250 * US : 5 * MS;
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
    env_ns("SNES9X_REMEX_READ_NS", P.read_byte_ns);
    env_ns("SNES9X_REMEX_WRITE_NS", P.write_byte_ns);
    env_ns("SNES9X_REMEX_SETUP_NS", P.access_setup_ns);
    env_ns("SNES9X_REMEX_PASS_NS", P.main_pass_ns);
    env_ns("SNES9X_REMEX_RELIABLE_NS", P.reliable_ns);
    env_ns("SNES9X_REMEX_USB_IRQ_NS", P.usb_irq_ns);
    env_ns("SNES9X_REMEX_USB_OUT_ALIGN_NS", P.usb_out_align_ns);
    env_ns("SNES9X_REMEX_CMD_SETUP_NS", P.cmd_setup_ns);
    env_ns("SNES9X_REMEX_CMD_NS", P.cmd_byte_ns);
    env_ns("SNES9X_REMEX_SD_NS", P.sd_op_ns);
    env_ns("SNES9X_REMEX_SD_BYTE_NS", P.sd_byte_ns);
    const char *h = getenv("SNES9X_REMEX_HOOK_HOLDOFF_MS");
    if (h && *h)
        P.hook_holdoff_ns = (ns_t)strtoll(h, nullptr, 10) * MS;
    const char *s = getenv("SNES9X_REMEX_USB_PACKETS_PER_MS");
    if (s && *s && atoi(s) > 0)
        P.usb_packet_ns = MS / atoi(s);
    s = getenv("SNES9X_REMEX_AUTOSAVE");
    if (s && *s)
        P.autosave = atoi(s) != 0;
    s = getenv("SNES9X_REMEX_QUIET");
    if (s && *s && atoi(s))
        P.log = false;
    s = getenv("SNES9X_REMEX_STATS");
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

void S9xRemexInit(void)
{
    if (device)
        return;
    // the frontend's port, or SNES9X_REMEX_PORT (0: off)
    long port = remex_port;
    const char *portstr = getenv("SNES9X_REMEX_PORT");
    if (portstr && *portstr)
    {
        char *end;
        port = strtol(portstr, &end, 10);
        if (*end || port < 0 || port > 65535)
        {
            fprintf(stderr, "[remex] SNES9X_REMEX_PORT=%s is not a port number; Remex is off\n", portstr);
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
    // the SD card: the frontend's folder, or SNES9X_REMEX_SD_ROOT (which
    // must exist), of the frontend's capacity or SNES9X_REMEX_SD_MIB
    uint64_t mib = sd_card_mib ? sd_card_mib : S9X_REMEX_SD_DEFAULT_MIB;
    const char *m = getenv("SNES9X_REMEX_SD_MIB");
    if (m && *m && strtoull(m, nullptr, 10) > 0)
        mib = strtoull(m, nullptr, 10);
    mib = std::min<uint64_t>(mib, (uint64_t)0xFFFFFFFF * sandbox_fs::CLUSTER_BYTES >> 20);
    const char *root = getenv("SNES9X_REMEX_SD_ROOT");
    if (root && *root)
        device->set_sd_root(root, "SNES9X_REMEX_SD_ROOT=", false, mib << 20);
    else if (!sd_card_folder.empty())
        device->set_sd_root(sd_card_folder.c_str(), "card folder ", true, mib << 20);
    else
        logf("filesystem: off (no card folder; set SNES9X_REMEX_SD_ROOT to a folder to serve it as the SD card)");
    logf("timing: %lld ns/byte read, %lld ns/byte write, %lld ns/access, USB %.2f MB/s",
         (long long)P.read_byte_ns, (long long)P.write_byte_ns, (long long)P.access_setup_ns,
         USB_PKT * 1e3 / P.usb_packet_ns);
    hook_enable_at = emu_ns + P.hook_holdoff_ns;
    S9xRemexEnabled = true;
    quit.store(false);
    device_thread = std::thread([] { device->run(); });
    std::atexit(S9xRemexDeinit);
}

void S9xRemexSetSDCard(const char *folder, uint32 capacity_mib)
{
    sd_card_folder = folder ? folder : "";
    sd_card_mib = capacity_mib;
}

void S9xRemexSetPort(uint16 port)
{
    remex_port = port;
}

const char *S9xRemexSDFolder(void)
{
    if (!sd_folder_in_use.empty())
        return sd_folder_in_use.c_str();
    return sd_card_folder.c_str();
}

void S9xRemexDeinit(void)
{
    if (!device)
        return;
    quit.store(true);
    if (device_thread.joinable())
        device_thread.join();
    device->close_all();
    device.reset();
    sd_folder_in_use.clear();
    S9xRemexEnabled = false;
#ifdef _WIN32
    timeEndPeriod(1);
#endif
}

void S9xRemexSetFrontend(const S9xRemexFrontend *fe)
{
    frontend.store(fe);
}

void S9xRemexPollSlow(void)
{
    const S9xRemexFrontend *f = frontend.load();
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

void S9xRemexEnterMainLoopSlow(void)
{
    bus.lock();
}

void S9xRemexLeaveMainLoopSlow(void)
{
    bus.unlock();
}

bool S9xRemexGetPPUSlow(uint16 addr, uint8 &byte)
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
    if (addr >= REMEX_CMD_START && addr < REMEX_CMD_END && (exe_active || (map_reg & 0x02)))
    {
        byte = snescmd[addr & 0x3FF];
        return true;
    }
    return false;
}

bool S9xRemexSetPPUSlow(uint16 addr, uint8 byte)
{
    if (addr >= 0xF000)
        return true; // ROM
    if (addr >= REMEX_CMD_START && addr < REMEX_CMD_END && (exe_active || (map_reg & 0x01)))
    {
        snescmd_store(addr, byte);
        // CMD $85 (temporarily kill the NMI hook): hooks off for 10 s
        if (addr == 0x2A00 && byte == 0x85)
            hook_enable_at = emu_ns + 10000.0 * MS;
        return true;
    }
    return false;
}

uint16 S9xRemexNmiSlow(uint16 vector)
{
    if (exe_active || !exe_present || emu_ns < hook_enable_at)
        return vector;
    exe_enter();
    return REMEX_CMD_EXE;
}

void S9xRemexResetSlow(void)
{
    exe_exit();
    hook_enable_at = emu_ns + P.hook_holdoff_ns;
}

void S9xRemexScanlineSlow(int32 master_cycles)
{
    // sample the watched bytes (see remex_watch_latch); the emulator holds bus
    if (watch_latch_count.load(std::memory_order_relaxed))
    {
        for (uint8_t i = 0; i < REMEX_MAX_WATCHERS; i++)
        {
            remex_watch_latch *l = &watch_latches[i];
            if (!l->used)
                continue;
            uint8_t b = latch_read(l->b_addr);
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
