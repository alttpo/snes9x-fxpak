/*****************************************************************************\
  FXPAK USB protocol v2 test device. See fxpak_usb2.h and README.md.

  Structure

  The device runs on its own thread and keeps the firmware's structure: the
  protocol code (a close port of the firmware's usbproto2.c) is written in the
  same blocking style, on top of the same two stream rings as cdcuser.c (512
  bytes in, 1024 bytes out) and the same 64-byte bulk endpoints.

  Time

  The device runs in wall-clock time, so that a host on the other end of the
  pipes sees real latencies. The MCU has a clock, `vclock`, that every
  modelled operation (an FPGA memory access, a USB interrupt) advances by its
  cost; when vclock gets more than PACE_AHEAD_NS ahead of the wall clock the
  thread sleeps until the wall clock catches up. The USB bus is modelled
  lazily: whenever the MCU's clock moves, the bus is advanced to it, moving
  one 64-byte packet per slot between the host pipes and the endpoints.

  Emulation normally runs a whole frame in a burst and then sleeps. While a
  host is connected, the emulator instead paces itself per scanline so that
  emulated time tracks the wall clock (within about a millisecond), and the
  device's memory accesses see the SNES state of the right moment. The
  emulator holds `bus` while it executes SNES code; the device takes it for
  each memory access, at a scanline boundary or while the emulator sleeps.
\*****************************************************************************/

#include "fxpak_usb2.h"

#ifdef FXPAK_USB2

#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <sys/select.h>
#include <sys/stat.h>
#include <unistd.h>

#include "snes9x.h"
#include "memmap.h"
#include "fscompat.h"

extern uint8 OpenBus;

bool S9xFxpakUsb2Enabled = false;

namespace {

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

/* Defaults model the FXPAK Pro with the STM32F401 MCU (sd2snes mk3-stm32);
   the LPC1754 build is within a few percent. All can be overridden from the
   environment (see read_params). */
struct Params
{
    /* One byte of an auto-incrementing FPGA memory read or write. The MCU
       runs SPI1 at APB2/2 = 42 MHz, so the byte itself takes 190 ns; around it
       spi_rx_byte waits for BSY and RXNE, FPGA_WAIT_RDY spends 16 NOPs and
       polls the FPGA's ready line, and the FPGA serves the access in the next
       free slot of the SNES bus (one or two per SNES CPU cycle of 6-12 master
       clocks) plus ROM_CYCLE_LEN+2 FPGA clocks. About 0.75 us per byte, or
       1.3 MB/s. */
    ns_t read_byte_ns = 750;
    ns_t write_byte_ns = 750;
    /* Starting a block access: set_mcu_addr (select, wait ready, 4 bytes,
       deselect), select, and the READ/WRITE command byte. */
    ns_t access_setup_ns = 2500;

    /* The full-speed bus carries at most 19 64-byte bulk packets per 1 ms
       frame; hosts typically schedule fewer for one CDC device. 17 packets
       per frame is about 1.09 MB/s, shared by both directions. */
    ns_t usb_packet_ns = MS / 17;
    /* MCU time the USB interrupt takes to move one packet between the OTG
       FIFO and a ring. */
    ns_t usb_irq_ns = 1500;
    /* Host latency: a write that finds the OUT direction idle starts at the
       next 1 ms USB frame. Back-to-back (pipelined) writes are not delayed.
       IN needs no such delay: the host keeps a read pending and polls. */
    ns_t usb_out_align_ns = MS;

    /* One pass of the game loop besides the USB handler: cli_entrycheck,
       sram_reliable, the SNES reset state over SPI. */
    ns_t main_pass_ns = 10 * US;
    /* snes_main_loop (SRAM CRC for auto-save) runs every 26 ticks of 10 ms. */
    ns_t main_loop_interval_ns = 260 * MS;
    /* Menu loop: sleep_ms(20) per pass. */
    ns_t menu_pass_ns = 20 * MS;

    /* Writing the .srm file: open/seek/close plus the data at about 2 MB/s. */
    ns_t sd_write_fixed_ns = 30 * MS;
    ns_t sd_write_byte_ns = 500;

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

/* How far the device's clock may run ahead of the wall clock before it
   sleeps, and how far ahead of / behind the wall clock emulated time may get
   before the emulator sleeps / gives up catching up. */
const ns_t PACE_AHEAD_NS = 1 * MS;
const ns_t EMU_AHEAD_NS = 1 * MS;
const ns_t EMU_BEHIND_NS = 4 * MS;

const ns_t STALL_NS = 1000 * MS;          /* P2_STALL_TICKS */
const ns_t OUT_OPEN_RETRY_NS = 5 * MS;    /* try to open the host's read end */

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
#define P2_CMD_START        (0x2A00)
#define P2_CMD_END          (0x2E00)
#define P2_CMD_EXE          (0x2C00)
#define P2_CMD_MAP          (0x2BB2)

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
    if (addr == P2_CMD_EXE)
        exe_present = v != 0;
    else if (addr == P2_CMD_MAP)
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

enum p2_status
{
    P2_OK = 0x00,
    P2_BAD_SEQ,
    P2_BAD_OPCODE,
    P2_BAD_LENGTH,
    P2_BAD_ARGUMENT,
    P2_BAD_ADDRESS,
    P2_ID_RANGE,
    P2_ID_IN_USE,
    P2_ID_NOT_FOUND,
    P2_SET_IN_USE,
    P2_NO_RESOURCES,
    P2_BUSY,
    P2_NOT_AVAILABLE,
    P2_IO_ERROR
};

#define P2_VERSION          (1)
#define P2_MAX_SETS         (32)
#define P2_MAX_WATCHERS     (16)
#define P2_REGION_POOL      (256)
#define P2_REQS_PER_SERVICE (8)
#define P2_FW_VERSION       (0x31554D45u) /* "EMU1" */

#define P2_OP_EXIT          (0x00)
#define P2_OP_HELLO         (0x01)
#define P2_OP_AUTOSAVE      (0x02)
#define P2_OP_SYNC_SRAM     (0x03)
#define P2_OP_SET_DEFINE    (0x10)
#define P2_OP_SET_FREE      (0x11)
#define P2_OP_SET_CLEAR     (0x12)
#define P2_OP_READ          (0x20)
#define P2_OP_WRITE         (0x30)
#define P2_OP_WATCH_ADD     (0x40)
#define P2_OP_WATCH_REMOVE  (0x41)
#define P2_OP_WATCH_CLEAR   (0x42)
#define P2_OP_CMD_READ      (0x50)
#define P2_OP_CMD_WRITE     (0x51)
#define P2_OP_WATCH_EVENT   (0xC0)
#define P2_CHANNEL_OOB      (0x80)

#define USB_PKT             (64)
#define USB_BLOCK_SIZE      (512)

typedef uint32_t p2_region_t;

struct p2_set
{
    uint16_t start;
    uint8_t count;
    uint8_t refs;
    uint16_t total;
};

struct p2_watcher
{
    uint32_t b_addr;
    uint8_t used;
    uint8_t mask;
    uint8_t n;
    uint8_t set;
    uint8_t prev;
    uint8_t skipped;
};

inline uint32_t region_addr(p2_region_t r) { return r & 0xFFFFFF; }
inline uint16_t region_size(p2_region_t r) { uint16_t s = r >> 24; return s ? s : 256; }
inline p2_region_t region_decode(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
inline bool region_valid(p2_region_t r) { return region_addr(r) + region_size(r) <= 0x1000000; }

class Device
{
  public:
    explicit Device(const std::string &base)
        : in_path(base + ".in"), out_path(base + ".out"), ctl_path(base + ".ctl")
    {
    }

    bool open_fifos();
    void run();
    void close_all();

  private:
    /* ---- host pipes ---- */
    std::string in_path, out_path, ctl_path;
    int in_fd = -1, out_fd = -1, ctl_fd = -1;
    std::string host_pending; /* written by the device, not yet taken by the pipe */
    std::string ctl_line;
    ns_t next_out_open = 0;

    void host_connect();
    void host_disconnect(const char *why);
    void try_open_out();
    bool flush_host_pending();
    void read_ctl();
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
    bool discard = false;   /* BREAK on */
    ns_t bus_time = 0;
    bool prefer_in = false;
    /* host controller: the next OUT packet, read from the pipe */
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
    void enter_proto2(const uint8_t *nonce);

    /* ---- usbproto2.c ---- */
    bool p2_active = false;
    bool p2_abort = false;
    bool p2_exit = false;
    uint8_t p2_expect_seq = 0;
    uint8_t p2_oob_seq = 0;
    uint8_t p2_watcher_count = 0;
    p2_region_t p2_pool[P2_REGION_POOL];
    uint16_t p2_pool_used = 0;
    p2_set p2_sets[P2_MAX_SETS];
    p2_watcher p2_watchers[P2_MAX_WATCHERS];
    uint8_t p2_buf[256];

    bool p2_should_stop();
    int p2_rx(uint8_t *dst, uint32_t n);
    int p2_skip(uint32_t n) { return p2_rx(nullptr, n); }
    int p2_tx(const uint8_t *src, uint32_t n);
    int p2_tx_header(uint8_t op, uint8_t seq, uint8_t status, uint16_t len);
    void p2_reply(uint8_t op, uint8_t seq, uint8_t status);
    void p2_reply_u8(uint8_t op, uint8_t seq, uint8_t status, uint8_t value);
    void p2_fail(uint8_t op, uint8_t seq, uint32_t remaining, uint8_t status);
    int p2_rx_fixed(uint8_t op, uint8_t seq, uint16_t len, uint8_t *dst, uint16_t want);
    int p2_tx_regions(const p2_region_t *regions, uint8_t count);
    int p2_rx_region_write(uint32_t addr, uint16_t size);
    uint8_t p2_state_flags();
    void p2_send_hello(uint8_t seq, const uint8_t *nonce);
    void op_exit(uint8_t op, uint8_t seq, uint16_t len);
    void op_hello(uint8_t op, uint8_t seq, uint16_t len);
    void op_autosave(uint8_t op, uint8_t seq, uint16_t len);
    void op_sync_sram(uint8_t op, uint8_t seq, uint16_t len);
    void op_set_define(uint8_t op, uint8_t seq, uint16_t len);
    void p2_set_free(uint8_t id);
    void op_set_free(uint8_t op, uint8_t seq, uint16_t len);
    void op_set_clear(uint8_t op, uint8_t seq, uint16_t len);
    void op_read_set(uint8_t op, uint8_t seq, uint16_t len);
    void op_read_inline(uint8_t op, uint8_t seq, uint16_t len);
    void op_write_set(uint8_t op, uint8_t seq, uint16_t len);
    void op_write_inline(uint8_t op, uint8_t seq, uint16_t len);
    void op_cmd_read(uint8_t op, uint8_t seq, uint16_t len);
    void op_cmd_write(uint8_t op, uint8_t seq, uint16_t len);
    void op_watch_add(uint8_t op, uint8_t seq, uint16_t len);
    void p2_watch_remove(uint8_t wid);
    void op_watch_remove(uint8_t op, uint8_t seq, uint16_t len);
    void op_watch_clear(uint8_t op, uint8_t seq, uint16_t len);
    void p2_watch_fire(uint8_t wid, uint8_t b);
    void p2_watch_pass();
    void p2_dispatch(uint8_t op, uint8_t seq, uint16_t len);
    void usbproto2_reset();
    void usbproto2_start(const uint8_t *nonce);
    void usbproto2_service();

    /* ---- statistics ---- */
    struct
    {
        uint64_t host_in = 0, host_out = 0, requests = 0, events = 0, skips = 0;
    } stats;
    ns_t next_stats = 0;
    void print_stats();
};

/*****************************************************************************
 * host pipes
 *****************************************************************************/

bool make_fifo(const std::string &path)
{
    struct stat st;
    if (stat(path.c_str(), &st) == 0)
    {
        if (S_ISFIFO(st.st_mode))
            return true;
        logf("%s exists and is not a FIFO", path.c_str());
        return false;
    }
    if (mkfifo(path.c_str(), 0600) != 0)
    {
        logf("mkfifo %s: %s", path.c_str(), strerror(errno));
        return false;
    }
    return true;
}

bool Device::open_fifos()
{
    if (!make_fifo(in_path) || !make_fifo(out_path) || !make_fifo(ctl_path))
        return false;
    // Opening the read ends non-blocking succeeds without a writer. The
    // control pipe is also opened for writing so it never reads EOF.
    in_fd = open(in_path.c_str(), O_RDONLY | O_NONBLOCK);
    ctl_fd = open(ctl_path.c_str(), O_RDWR | O_NONBLOCK);
    if (in_fd < 0 || ctl_fd < 0)
    {
        logf("open: %s", strerror(errno));
        return false;
    }
    logf("host writes %s, reads %s, control %s", in_path.c_str(), out_path.c_str(), ctl_path.c_str());
    return true;
}

void Device::close_all()
{
    if (in_fd >= 0) close(in_fd);
    if (out_fd >= 0) close(out_fd);
    if (ctl_fd >= 0) close(ctl_fd);
    in_fd = out_fd = ctl_fd = -1;
}

/* A writer appeared on the input pipe: the host opened the port. */
void Device::host_connect()
{
    host_connected.store(true);
    logf("host connected");
}

/* The host closed the port (DTR drop): end any session and forget data
   addressed to it. Closing our write end lets the output pipe empty. */
void Device::host_disconnect(const char *why)
{
    if (host_connected.load())
        logf("host disconnected (%s)", why);
    host_connected.store(false);
    reset_requested = true;
    host_out_have = false;
    out_idle = true;
    if (in_fd >= 0)
        close(in_fd);
    in_fd = open(in_path.c_str(), O_RDONLY | O_NONBLOCK);
    if (out_fd >= 0)
        close(out_fd);
    out_fd = -1;
    host_pending.clear();
}

void Device::try_open_out()
{
    if (out_fd >= 0)
        return;
    ns_t w = wall_ns();
    if (w < next_out_open)
        return;
    next_out_open = w + OUT_OPEN_RETRY_NS;
    // fails with ENXIO until the host has the read end open
    out_fd = open(out_path.c_str(), O_WRONLY | O_NONBLOCK);
}

bool Device::flush_host_pending()
{
    while (!host_pending.empty())
    {
        if (out_fd < 0)
            return false;
        ssize_t n = write(out_fd, host_pending.data(), host_pending.size());
        if (n > 0)
        {
            host_pending.erase(0, n);
            continue;
        }
        if (n < 0 && errno == EPIPE)
        {
            host_disconnect("output pipe closed");
            return false;
        }
        return false;
    }
    return true;
}

/* Control pipe, one command per line:
     break       a timed CDC SEND_BREAK: reset everything
     break on    reset, and discard received data until "break off"
     break off   stop discarding */
void Device::read_ctl()
{
    char buf[256];
    ssize_t n;
    while ((n = read(ctl_fd, buf, sizeof(buf))) > 0)
    {
        ctl_line.append(buf, n);
        size_t nl;
        while ((nl = ctl_line.find('\n')) != std::string::npos)
        {
            std::string line = ctl_line.substr(0, nl);
            ctl_line.erase(0, nl + 1);
            while (!line.empty() && (line.back() == '\r' || line.back() == ' '))
                line.pop_back();
            if (line == "break")
            {
                logf("break");
                reset_requested = true;
            }
            else if (line == "break on")
            {
                logf("break on");
                reset_requested = true;
                discard = true;
            }
            else if (line == "break off")
            {
                logf("break off");
                discard = false;
            }
            else if (!line.empty())
                logf("unknown control command '%s'", line.c_str());
        }
    }
}

/* Wait up to timeout for something to happen on the pipes the device would
   react to right now. */
void Device::wait_fds(ns_t timeout)
{
    fd_set rfds, wfds;
    FD_ZERO(&rfds);
    FD_ZERO(&wfds);
    int maxfd = ctl_fd;
    FD_SET(ctl_fd, &rfds);
    // only wake for input that the OUT endpoint can take
    if (host_connected.load() && !out_held && !host_out_have && in_fd >= 0)
    {
        FD_SET(in_fd, &rfds);
        if (in_fd > maxfd) maxfd = in_fd;
    }
    if (!host_pending.empty() && out_fd >= 0)
    {
        FD_SET(out_fd, &wfds);
        if (out_fd > maxfd) maxfd = out_fd;
    }
    if (timeout < 0)
        timeout = 0;
    struct timeval tv;
    tv.tv_sec = timeout / 1000000000;
    tv.tv_usec = (timeout % 1000000000) / 1000;
    select(maxfd + 1, &rfds, &wfds, nullptr, &tv);
    read_ctl();
}

/*****************************************************************************
 * USB bus and CDC endpoints
 *****************************************************************************/

/* The host sends one OUT packet, if it has data and the endpoint is free. */
bool Device::usb_try_out()
{
    if (out_held || in_fd < 0)
        return false;
    if (!host_out_have)
    {
        ssize_t n = read(in_fd, host_out, sizeof(host_out));
        if (n == 0)
        {
            // no writer: the port is closed
            if (host_connected.load())
                host_disconnect("input pipe closed");
            return false;
        }
        if (n < 0)
        {
            out_idle = true;
            return false;
        }
        if (!host_connected.load())
            host_connect();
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
    if (discard)
        return true;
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
    try_open_out();
    if (out_fd < 0)
        return false;
    if (in_pkt_len)
    {
        ssize_t n = write(out_fd, in_pkt, in_pkt_len);
        if (n < 0)
        {
            if (errno == EPIPE)
                host_disconnect("output pipe closed");
            // EAGAIN: the host is not reading, the packet stays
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

/* Sleep while the MCU's clock is too far ahead of the wall clock. */
void Device::pace()
{
    ns_t ahead = vclock - wall_ns();
    if (ahead > PACE_AHEAD_NS)
        std::this_thread::sleep_for(std::chrono::nanoseconds(ahead));
}

/* The MCU waits for the USB bus (CDC_Poll in a loop). If the bus has a packet
   to move, time jumps to when it is done (jump) or the thread waits for it;
   otherwise wait for the host for at most max_wait. */
void Device::wait_io(ns_t max_wait, bool jump)
{
    sync();
    usb_advance(vclock);
    cdc_poll();

    bool pending = tx_busy && out_fd >= 0 && host_pending.empty();
    ns_t done = bus_time + P.usb_packet_ns;
    if (!out_held && host_out_have)
    {
        if (!pending)
            done = std::max(bus_time, host_out_start) + P.usb_packet_ns;
        pending = true;
    }
    if (!pending && !out_held && host_connected.load() && in_fd >= 0)
    {
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(in_fd, &rfds);
        struct timeval tv = {0, 0};
        pending = select(in_fd + 1, &rfds, nullptr, nullptr, &tv) > 0;
    }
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
        read_ctl();
        return;
    }
    ns_t wait = max_wait;
    if (out_fd < 0 && (tx_busy || !host_pending.empty()))
        wait = std::min(wait, OUT_OPEN_RETRY_NS);
    if (!host_connected.load())
        wait = std::min(wait, 2 * MS); // the input pipe is probed, not selected
    wait_fds(wait);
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
    usbproto2_reset();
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

void Device::enter_proto2(const uint8_t *nonce)
{
    // CDC_StreamMode(1) empties both rings
    stream = true;
    rx.reset();
    tx.reset();
    tx_zlp = false;
    tx_flush = false;
    usbproto2_start(nonce);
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
        logf("escape: entering v2");
        enter_proto2(nonce);
        return;
    }
    logf("legacy command %02x (space %02x) is not emulated", cmd_buf[4], cmd_buf[5]);
    uint8_t resp[USB_BLOCK_SIZE] = {0};
    memcpy(resp, "USBA", 4);
    resp[4] = 0x0F; // USBINT_SERVER_OPCODE_RESPONSE
    resp[5] = 1;    // error
    p2_tx(resp, sizeof(resp));
    tx_flush_now();
    if (p2_abort)
    {
        p2_abort = false;
        reset_requested = true;
    }
}

/*****************************************************************************
 * usbproto2.c, ported. Kept close to the firmware so the two can be compared.
 *****************************************************************************/

bool Device::p2_should_stop()
{
    if (reset_requested || quit.load())
        p2_abort = true;
    return p2_abort;
}

int Device::p2_rx(uint8_t *dst, uint32_t n)
{
    uint8_t scratch_buf[32];
    sync();
    ns_t last = vclock;
    while (n)
    {
        if (p2_should_stop())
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
            p2_abort = true;
            return -1;
        }
        wait_io(1 * MS, true);
    }
    return 0;
}

int Device::p2_tx(const uint8_t *src, uint32_t n)
{
    sync();
    ns_t last = vclock;
    while (n)
    {
        if (p2_should_stop())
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
            p2_abort = true;
            return -1;
        }
        wait_io(1 * MS, true);
    }
    return 0;
}

int Device::p2_tx_header(uint8_t op, uint8_t seq, uint8_t status, uint16_t len)
{
    uint8_t hdr[5] = { op, seq, status, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8) };
    return p2_tx(hdr, sizeof(hdr));
}

void Device::p2_reply(uint8_t op, uint8_t seq, uint8_t status)
{
    p2_tx_header(op, seq, status, 0);
}

void Device::p2_reply_u8(uint8_t op, uint8_t seq, uint8_t status, uint8_t value)
{
    if (p2_tx_header(op, seq, status, 1))
        return;
    p2_tx(&value, 1);
}

void Device::p2_fail(uint8_t op, uint8_t seq, uint32_t remaining, uint8_t status)
{
    if (p2_skip(remaining))
        return;
    p2_reply(op, seq, status);
}

int Device::p2_rx_fixed(uint8_t op, uint8_t seq, uint16_t len, uint8_t *dst, uint16_t want)
{
    if (len != want)
    {
        p2_fail(op, seq, len, P2_BAD_LENGTH);
        return -1;
    }
    return p2_rx(dst, want);
}

int Device::p2_tx_regions(const p2_region_t *regions, uint8_t count)
{
    for (uint8_t i = 0; i < count; i++)
    {
        uint32_t addr = region_addr(regions[i]);
        uint16_t size = region_size(regions[i]);
        while (size)
        {
            uint16_t chunk = size < sizeof(p2_buf) ? size : sizeof(p2_buf);
            sram_readblock(p2_buf, addr, chunk);
            if (p2_tx(p2_buf, chunk))
                return -1;
            addr += chunk;
            size -= chunk;
        }
    }
    return 0;
}

int Device::p2_rx_region_write(uint32_t addr, uint16_t size)
{
    while (size)
    {
        uint16_t chunk = size < sizeof(p2_buf) ? size : sizeof(p2_buf);
        if (p2_rx(p2_buf, chunk))
            return -1;
        sram_writeblock(p2_buf, addr, chunk);
        addr += chunk;
        size -= chunk;
    }
    return 0;
}

uint8_t Device::p2_state_flags()
{
    return (autosave_enabled() ? 0x01 : 0) | (autosave_override >= 0 ? 0x02 : 0);
}

void Device::p2_send_hello(uint8_t seq, const uint8_t *nonce)
{
    uint8_t p[16];
    uint32_t fwver = P2_FW_VERSION;
    memcpy(p, nonce, 4);
    p[4] = P2_VERSION;
    p[5] = P2_MAX_SETS;
    p[6] = P2_MAX_WATCHERS;
    p[7] = p2_state_flags();
    p[8] = P2_REGION_POOL & 0xFF;
    p[9] = P2_REGION_POOL >> 8;
    p[10] = fwver & 0xFF;
    p[11] = (fwver >> 8) & 0xFF;
    p[12] = (fwver >> 16) & 0xFF;
    p[13] = (fwver >> 24) & 0xFF;
    p[14] = 0;
    p[15] = 0;
    if (p2_tx_header(P2_OP_HELLO, seq, P2_OK, sizeof(p)))
        return;
    p2_tx(p, sizeof(p));
}

void Device::op_exit(uint8_t op, uint8_t seq, uint16_t len)
{
    if (len)
    {
        p2_fail(op, seq, len, P2_BAD_LENGTH);
        return;
    }
    p2_reply(op, seq, P2_OK);
    tx_flush_now();
    sync();
    ns_t start = vclock;
    while (!tx_idle())
    {
        if (p2_should_stop())
            return;
        cdc_poll();
        if (vclock - start > STALL_NS)
            break;
        wait_io(1 * MS, true);
    }
    p2_exit = true;
}

void Device::op_hello(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t nonce[4];
    if (p2_rx_fixed(op, seq, len, nonce, 4))
        return;
    p2_send_hello(seq, nonce);
}

void Device::op_autosave(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t mode;
    if (p2_rx_fixed(op, seq, len, &mode, 1))
        return;
    if (mode > 2)
    {
        p2_reply(op, seq, P2_BAD_ARGUMENT);
        return;
    }
    autosave_override = (mode == 2) ? -1 : (int8_t)mode;
    p2_reply_u8(op, seq, P2_OK, p2_state_flags());
}

void Device::op_sync_sram(uint8_t op, uint8_t seq, uint16_t len)
{
    if (len)
    {
        p2_fail(op, seq, len, P2_BAD_LENGTH);
        return;
    }
    if (!game_active() || !sram_bytes())
    {
        p2_reply(op, seq, P2_NOT_AVAILABLE);
        return;
    }
    // MSU-1 is not emulated: never BUSY
    save_srm();
    autosave_mark_saved();
    p2_reply(op, seq, P2_OK);
}

void Device::op_set_define(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t hdr[2];
    if (len < 2)
    {
        p2_fail(op, seq, len, P2_BAD_LENGTH);
        return;
    }
    if (p2_rx(hdr, 2))
        return;
    uint8_t id = hdr[0];
    uint8_t count = hdr[1];
    uint16_t remaining = len - 2;

    if (remaining != 4 * (uint16_t)count) { p2_fail(op, seq, remaining, P2_BAD_LENGTH); return; }
    if (id >= P2_MAX_SETS)                { p2_fail(op, seq, remaining, P2_ID_RANGE); return; }
    if (p2_sets[id].count)                { p2_fail(op, seq, remaining, P2_ID_IN_USE); return; }
    if (count == 0)                       { p2_fail(op, seq, remaining, P2_BAD_ARGUMENT); return; }
    if (p2_pool_used + count > P2_REGION_POOL) { p2_fail(op, seq, remaining, P2_NO_RESOURCES); return; }

    uint32_t total = 0;
    bool bad = false;
    for (uint8_t i = 0; i < count; i++)
    {
        uint8_t raw[4];
        if (p2_rx(raw, 4))
            return;
        p2_region_t r = region_decode(raw);
        if (!region_valid(r))
            bad = true;
        p2_pool[p2_pool_used + i] = r;
        total += region_size(r);
    }
    if (bad)
    {
        p2_reply(op, seq, P2_BAD_ADDRESS);
        return;
    }

    p2_sets[id].start = p2_pool_used;
    p2_sets[id].count = count;
    p2_sets[id].refs = 0;
    p2_sets[id].total = total;
    p2_pool_used += count;

    if (p2_tx_header(op, seq, P2_OK, 2))
        return;
    uint8_t t[2] = { (uint8_t)(total & 0xFF), (uint8_t)(total >> 8) };
    p2_tx(t, 2);
}

void Device::p2_set_free(uint8_t id)
{
    p2_set *set = &p2_sets[id];
    uint16_t start = set->start;
    uint8_t count = set->count;
    memmove(&p2_pool[start], &p2_pool[start + count], (p2_pool_used - start - count) * sizeof(p2_region_t));
    p2_pool_used -= count;
    for (uint8_t i = 0; i < P2_MAX_SETS; i++)
    {
        if (p2_sets[i].count && p2_sets[i].start > start)
            p2_sets[i].start -= count;
    }
    set->count = 0;
    set->total = 0;
    set->refs = 0;
}

void Device::op_set_free(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t id;
    if (p2_rx_fixed(op, seq, len, &id, 1))
        return;
    if (id >= P2_MAX_SETS)  { p2_reply(op, seq, P2_ID_RANGE); return; }
    if (!p2_sets[id].count) { p2_reply(op, seq, P2_ID_NOT_FOUND); return; }
    if (p2_sets[id].refs)   { p2_reply(op, seq, P2_SET_IN_USE); return; }
    p2_set_free(id);
    p2_reply(op, seq, P2_OK);
}

void Device::op_set_clear(uint8_t op, uint8_t seq, uint16_t len)
{
    if (len)
    {
        p2_fail(op, seq, len, P2_BAD_LENGTH);
        return;
    }
    for (uint8_t i = 0; i < P2_MAX_SETS; i++)
    {
        if (p2_sets[i].count && p2_sets[i].refs)
        {
            p2_reply(op, seq, P2_SET_IN_USE);
            return;
        }
    }
    memset(p2_sets, 0, sizeof(p2_sets));
    p2_pool_used = 0;
    p2_reply(op, seq, P2_OK);
}

void Device::op_read_set(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t id;
    if (p2_rx_fixed(op, seq, len, &id, 1))
        return;
    if (id >= P2_MAX_SETS)  { p2_reply(op, seq, P2_ID_RANGE); return; }
    if (!p2_sets[id].count) { p2_reply(op, seq, P2_ID_NOT_FOUND); return; }
    p2_set *set = &p2_sets[id];
    if (p2_tx_header(op, seq, P2_OK, set->total))
        return;
    p2_tx_regions(&p2_pool[set->start], set->count);
}

void Device::op_read_inline(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t count = op & 0x0F;
    uint8_t raw[4 * 15];
    p2_region_t regions[15];
    uint32_t total = 0;
    bool bad = false;

    if (p2_rx_fixed(op, seq, len, raw, 4 * count))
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
        p2_reply(op, seq, P2_BAD_ADDRESS);
        return;
    }
    if (p2_tx_header(op, seq, P2_OK, total))
        return;
    p2_tx_regions(regions, count);
}

void Device::op_write_set(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t id;
    if (len < 1)
    {
        p2_fail(op, seq, len, P2_BAD_LENGTH);
        return;
    }
    if (p2_rx(&id, 1))
        return;
    uint16_t remaining = len - 1;
    if (id >= P2_MAX_SETS)              { p2_fail(op, seq, remaining, P2_ID_RANGE); return; }
    if (!p2_sets[id].count)             { p2_fail(op, seq, remaining, P2_ID_NOT_FOUND); return; }
    if (remaining != p2_sets[id].total) { p2_fail(op, seq, remaining, P2_BAD_LENGTH); return; }

    p2_set *set = &p2_sets[id];
    for (uint8_t i = 0; i < set->count; i++)
    {
        p2_region_t r = p2_pool[set->start + i];
        if (p2_rx_region_write(region_addr(r), region_size(r)))
            return;
    }
    p2_reply(op, seq, P2_OK);
}

void Device::op_write_inline(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t count = op & 0x0F;
    uint32_t remaining = len;

    for (uint8_t i = 0; i < count; i++)
    {
        uint8_t raw[4];
        if (remaining < 4) { p2_fail(op, seq, remaining, P2_BAD_LENGTH); return; }
        if (p2_rx(raw, 4))
            return;
        remaining -= 4;
        p2_region_t r = region_decode(raw);
        uint16_t size = region_size(r);
        if (remaining < size)  { p2_fail(op, seq, remaining, P2_BAD_LENGTH); return; }
        if (!region_valid(r))  { p2_fail(op, seq, remaining, P2_BAD_ADDRESS); return; }
        if (p2_rx_region_write(region_addr(r), size))
            return;
        remaining -= size;
    }
    if (remaining)
    {
        p2_fail(op, seq, remaining, P2_BAD_LENGTH);
        return;
    }
    p2_reply(op, seq, P2_OK);
}

void Device::op_cmd_read(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t p[4];
    if (p2_rx_fixed(op, seq, len, p, 4))
        return;
    uint16_t addr = p[0] | ((uint16_t)p[1] << 8);
    uint16_t size = p[2] | ((uint16_t)p[3] << 8);
    if (size == 0) { p2_reply(op, seq, P2_BAD_ARGUMENT); return; }
    if (addr < P2_CMD_START || (uint32_t)addr + size > P2_CMD_END)
    {
        p2_reply(op, seq, P2_BAD_ADDRESS);
        return;
    }
    if (p2_tx_header(op, seq, P2_OK, size))
        return;
    while (size)
    {
        uint16_t chunk = std::min<uint16_t>(size, sizeof(p2_buf));
        snescmd_readblock(p2_buf, addr, chunk);
        if (p2_tx(p2_buf, chunk))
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
        p2_fail(op, seq, len, P2_BAD_LENGTH);
        return;
    }
    if (p2_rx(p, 2))
        return;
    uint16_t addr = p[0] | ((uint16_t)p[1] << 8);
    uint16_t size = len - 2;
    if (addr < P2_CMD_START || (uint32_t)addr + size > P2_CMD_END)
    {
        p2_fail(op, seq, size, P2_BAD_ADDRESS);
        return;
    }

    int exe = -1;
    while (size)
    {
        uint16_t chunk = std::min<uint16_t>(size, sizeof(p2_buf));
        if (p2_rx(p2_buf, chunk))
            return;
        if (addr <= P2_CMD_EXE && P2_CMD_EXE < addr + chunk)
        {
            uint16_t at = P2_CMD_EXE - addr;
            exe = p2_buf[at];
            if (at)
                snescmd_writeblock(p2_buf, addr, at);
            if (at + 1 < chunk)
                snescmd_writeblock(p2_buf + at + 1, P2_CMD_EXE + 1, chunk - at - 1);
        }
        else
            snescmd_writeblock(p2_buf, addr, chunk);
        addr += chunk;
        size -= chunk;
    }
    if (exe >= 0)
    {
        uint8_t b = (uint8_t)exe;
        snescmd_writeblock(&b, P2_CMD_EXE, 1);
    }
    p2_reply(op, seq, P2_OK);
}

void Device::op_watch_add(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t p[7];
    if (p2_rx_fixed(op, seq, len, p, 7))
        return;
    uint8_t wid = p[0];
    uint32_t b_addr = (uint32_t)p[1] | ((uint32_t)p[2] << 8) | ((uint32_t)p[3] << 16);
    uint8_t k = p[4];
    uint8_t n = p[5];
    uint8_t set = p[6];

    if (wid >= P2_MAX_WATCHERS || set >= P2_MAX_SETS) { p2_reply(op, seq, P2_ID_RANGE); return; }
    if (p2_watchers[wid].used)                         { p2_reply(op, seq, P2_ID_IN_USE); return; }
    if (!p2_sets[set].count)                           { p2_reply(op, seq, P2_ID_NOT_FOUND); return; }
    if (k < 1 || k > 8 || (uint16_t)n >= (1u << k))    { p2_reply(op, seq, P2_BAD_ARGUMENT); return; }

    p2_watcher *w = &p2_watchers[wid];
    w->b_addr = b_addr;
    w->mask = (uint8_t)((1u << k) - 1);
    w->n = n;
    w->set = set;
    w->skipped = 0;
    w->prev = ((sram_readbyte(b_addr) & w->mask) == n);
    w->used = 1;
    p2_sets[set].refs++;
    p2_watcher_count++;
    p2_reply(op, seq, P2_OK);
}

void Device::p2_watch_remove(uint8_t wid)
{
    p2_watcher *w = &p2_watchers[wid];
    p2_sets[w->set].refs--;
    w->used = 0;
    p2_watcher_count--;
}

void Device::op_watch_remove(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t wid;
    if (p2_rx_fixed(op, seq, len, &wid, 1))
        return;
    if (wid >= P2_MAX_WATCHERS) { p2_reply(op, seq, P2_ID_RANGE); return; }
    if (!p2_watchers[wid].used) { p2_reply(op, seq, P2_ID_NOT_FOUND); return; }
    p2_watch_remove(wid);
    p2_reply(op, seq, P2_OK);
}

void Device::op_watch_clear(uint8_t op, uint8_t seq, uint16_t len)
{
    if (len)
    {
        p2_fail(op, seq, len, P2_BAD_LENGTH);
        return;
    }
    for (uint8_t i = 0; i < P2_MAX_WATCHERS; i++)
    {
        if (p2_watchers[i].used)
            p2_watch_remove(i);
    }
    p2_reply(op, seq, P2_OK);
}

void Device::p2_watch_fire(uint8_t wid, uint8_t b)
{
    p2_watcher *w = &p2_watchers[wid];
    p2_set *set = &p2_sets[w->set];

    if (tx.space() < tx.size / 2)
    {
        if (w->skipped < 255)
            w->skipped++;
        stats.skips++;
        return;
    }
    stats.events++;
    if (p2_tx_header(P2_OP_WATCH_EVENT, p2_oob_seq++, P2_OK, 3 + set->total))
        return;
    uint8_t p[3] = { wid, b, w->skipped };
    w->skipped = 0;
    if (p2_tx(p, 3))
        return;
    p2_tx_regions(&p2_pool[set->start], set->count);
}

void Device::p2_watch_pass()
{
    uint8_t b[P2_MAX_WATCHERS];
    uint8_t i, j;

    if (!p2_watcher_count)
        return;

    for (i = 0; i < P2_MAX_WATCHERS; i++)
    {
        if (!p2_watchers[i].used)
            continue;
        for (j = 0; j < i; j++)
        {
            if (p2_watchers[j].used && p2_watchers[j].b_addr == p2_watchers[i].b_addr)
                break;
        }
        b[i] = (j < i) ? b[j] : sram_readbyte(p2_watchers[i].b_addr);
    }

    for (i = 0; i < P2_MAX_WATCHERS && !p2_abort; i++)
    {
        p2_watcher *w = &p2_watchers[i];
        if (!w->used)
            continue;
        uint8_t match = ((b[i] & w->mask) == w->n);
        if (match && !w->prev)
            p2_watch_fire(i, b[i]);
        w->prev = match;
    }
}

void Device::p2_dispatch(uint8_t op, uint8_t seq, uint16_t len)
{
    uint8_t rop = op & ~P2_CHANNEL_OOB;
    stats.requests++;

    if (seq != p2_expect_seq)
    {
        uint8_t expected = p2_expect_seq;
        p2_expect_seq = seq + 1;
        if (p2_skip(len))
            return;
        p2_reply_u8(rop, seq, P2_BAD_SEQ, expected);
        return;
    }
    p2_expect_seq = seq + 1;

    if (!(op & P2_CHANNEL_OOB))
    {
        switch (op)
        {
            case P2_OP_EXIT:         op_exit(op, seq, len); return;
            case P2_OP_HELLO:        op_hello(op, seq, len); return;
            case P2_OP_AUTOSAVE:     op_autosave(op, seq, len); return;
            case P2_OP_SYNC_SRAM:    op_sync_sram(op, seq, len); return;
            case P2_OP_SET_DEFINE:   op_set_define(op, seq, len); return;
            case P2_OP_SET_FREE:     op_set_free(op, seq, len); return;
            case P2_OP_SET_CLEAR:    op_set_clear(op, seq, len); return;
            case P2_OP_WATCH_ADD:    op_watch_add(op, seq, len); return;
            case P2_OP_WATCH_REMOVE: op_watch_remove(op, seq, len); return;
            case P2_OP_WATCH_CLEAR:  op_watch_clear(op, seq, len); return;
            case P2_OP_CMD_READ:     op_cmd_read(op, seq, len); return;
            case P2_OP_CMD_WRITE:    op_cmd_write(op, seq, len); return;
            default: break;
        }
        if ((op & 0xF0) == P2_OP_READ)
        {
            if (op == P2_OP_READ) op_read_set(op, seq, len);
            else op_read_inline(op, seq, len);
            return;
        }
        if ((op & 0xF0) == P2_OP_WRITE)
        {
            if (op == P2_OP_WRITE) op_write_set(op, seq, len);
            else op_write_inline(op, seq, len);
            return;
        }
    }
    p2_fail(rop, seq, len, P2_BAD_OPCODE);
}

void Device::usbproto2_reset()
{
    if (p2_active)
        logf("v2 session ended");
    p2_active = false;
    p2_abort = false;
    p2_exit = false;
    p2_expect_seq = 0;
    p2_oob_seq = 0;
    p2_pool_used = 0;
    p2_watcher_count = 0;
    memset(p2_sets, 0, sizeof(p2_sets));
    memset(p2_watchers, 0, sizeof(p2_watchers));
    autosave_override = -1;
}

void Device::usbproto2_start(const uint8_t *nonce)
{
    uint8_t n[4];
    memcpy(n, nonce, 4);
    usbproto2_reset();
    p2_active = true;
    p2_send_hello(0xFF, n);
    tx_flush_now();
    if (p2_abort)
        reset_requested = true;
}

void Device::usbproto2_service()
{
    uint8_t hdr[4];

    if (!p2_active)
        return;

    cdc_poll();
    p2_watch_pass();
    for (int i = 0; i < P2_REQS_PER_SERVICE && !p2_abort && !p2_exit; i++)
    {
        if (rx.avail() < sizeof(hdr))
        {
            cdc_poll();
            if (rx.avail() < sizeof(hdr))
                break;
        }
        rx_read(hdr, sizeof(hdr));
        p2_dispatch(hdr[0], hdr[1], hdr[2] | ((uint16_t)hdr[3] << 8));
        if (!p2_abort && !p2_exit)
            p2_watch_pass();
    }
    tx_flush_now();

    if (p2_abort || p2_exit)
        reset_requested = true;
}

/*****************************************************************************
 * main loop
 *****************************************************************************/

void Device::print_stats()
{
    static uint64_t last_in = 0, last_out = 0, last_ev = 0, last_sk = 0, last_rq = 0;
    double secs = P.stats_interval_ns / 1e9;
    logf("stats: host->dev %.1f KB/s, dev->host %.1f KB/s, %.0f req/s, %.1f events/s, %llu skipped",
         (stats.host_in - last_in) / secs / 1000, (stats.host_out - last_out) / secs / 1000,
         (stats.requests - last_rq) / secs, (stats.events - last_ev) / secs,
         (unsigned long long)(stats.skips - last_sk));
    last_in = stats.host_in;
    last_out = stats.host_out;
    last_ev = stats.events;
    last_sk = stats.skips;
    last_rq = stats.requests;
}

void Device::run()
{
    vclock = wall_ns();
    bus_time = vclock;
    next_main_loop = vclock;
    next_stats = vclock + P.stats_interval_ns;

    while (!quit.load())
    {
        sync();
        usb_advance(vclock);
        check_connect();

        if (p2_active)
            usbproto2_service();
        else
            legacy_service();
        check_connect();

        bool in_game = game_active();
        if (in_game)
        {
            spend(P.main_pass_ns);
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
            ns_t wait = (p2_active && p2_watcher_count) ? 250 * US : 5 * MS;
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
    env_ns("SNES9X_FXPAK_USB_IRQ_NS", P.usb_irq_ns);
    env_ns("SNES9X_FXPAK_USB_OUT_ALIGN_NS", P.usb_out_align_ns);
    env_ns("SNES9X_FXPAK_CMD_SETUP_NS", P.cmd_setup_ns);
    env_ns("SNES9X_FXPAK_CMD_NS", P.cmd_byte_ns);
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

void S9xFxpakUsb2Init(void)
{
    const char *base = getenv("SNES9X_FXPAK_PIPE");
    if (!base || !*base || device)
        return;
    read_params();
    // a host closing its read end must not kill the emulator
    signal(SIGPIPE, SIG_IGN);
    device.reset(new Device(base));
    if (!device->open_fifos())
    {
        device->close_all();
        device.reset();
        return;
    }
    logf("timing: %lld ns/byte read, %lld ns/byte write, %lld ns/access, USB %.2f MB/s",
         (long long)P.read_byte_ns, (long long)P.write_byte_ns, (long long)P.access_setup_ns,
         USB_PKT * 1e3 / P.usb_packet_ns);
    hook_enable_at = emu_ns + P.hook_holdoff_ns;
    S9xFxpakUsb2Enabled = true;
    quit.store(false);
    device_thread = std::thread([] { device->run(); });
    std::atexit(S9xFxpakUsb2Deinit);
}

void S9xFxpakUsb2Deinit(void)
{
    if (!device)
        return;
    quit.store(true);
    if (device_thread.joinable())
        device_thread.join();
    device->close_all();
    device.reset();
    S9xFxpakUsb2Enabled = false;
}

void S9xFxpakUsb2EnterMainLoopSlow(void)
{
    bus.lock();
}

void S9xFxpakUsb2LeaveMainLoopSlow(void)
{
    bus.unlock();
}

bool S9xFxpakUsb2GetPPUSlow(uint16 addr, uint8 &byte)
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
    if (addr >= P2_CMD_START && addr < P2_CMD_END && (exe_active || (map_reg & 0x02)))
    {
        byte = snescmd[addr & 0x3FF];
        return true;
    }
    return false;
}

bool S9xFxpakUsb2SetPPUSlow(uint16 addr, uint8 byte)
{
    if (addr >= 0xF000)
        return true; // ROM
    if (addr >= P2_CMD_START && addr < P2_CMD_END && (exe_active || (map_reg & 0x01)))
    {
        snescmd_store(addr, byte);
        // CMD $85 (temporarily kill the NMI hook): hooks off for 10 s
        if (addr == 0x2A00 && byte == 0x85)
            hook_enable_at = emu_ns + 10000.0 * MS;
        return true;
    }
    return false;
}

uint16 S9xFxpakUsb2NmiSlow(uint16 vector)
{
    if (exe_active || !exe_present || emu_ns < hook_enable_at)
        return vector;
    exe_enter();
    return P2_CMD_EXE;
}

void S9xFxpakUsb2ResetSlow(void)
{
    exe_exit();
    hook_enable_at = emu_ns + P.hook_holdoff_ns;
}

void S9xFxpakUsb2ScanlineSlow(int32 master_cycles)
{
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
