/*****************************************************************************\
  Remex: snes9x as a Remex (Retro Memory Extensions) device, an emulated
  FXPAK.

  Emulates the FXPAK's CDC serial port running Remex (see the sd2snes
  firmware's src/REMEX.md) over a TCP connection on 127.0.0.1, with
  the timing of the USB full-speed bus and of the MCU's FPGA/SPI access to cart
  memory modelled, so a host sees roughly the data rates and latencies of the
  real device. See remex/README.md.

  On by default: the frontend sets the port (S9xRemexSetPort; snes9x's
  setting, 24940 unless changed), and SNES9X_REMEX_PORT overrides it (0:
  off). The filesystem opcodes are served from a virtual SD card: a folder
  in the frontend's per-user storage (S9xRemexSetSDCard; sandbox_fs.h).
  SNES9X_REMEX_SD_ROOT names another folder instead, and SNES9X_REMEX_SD_MIB
  another capacity (for tests).
\*****************************************************************************/

#ifndef S9X_REMEX_H
#define S9X_REMEX_H

#include "port.h"

/* the SD card's capacity when the frontend sets none: 32 GiB */
#define S9X_REMEX_SD_DEFAULT_MIB 32768
/* the TCP port hosts such as SNI look for */
#define S9X_REMEX_DEFAULT_PORT 24940

#ifdef REMEX_SUPPORT

extern bool S9xRemexEnabled;

/* The SD card: folder (UTF-8) is created on first use; the card holds at
   most capacity_mib MiB of files (0: S9X_REMEX_SD_DEFAULT_MIB). Call before
   S9xRemexInit. Without a folder, the filesystem is off unless
   SNES9X_REMEX_SD_ROOT is set. */
void S9xRemexSetSDCard(const char *folder, uint32 capacity_mib);
/* The TCP port to listen on (127.0.0.1); 0, the default, is off.
   SNES9X_REMEX_PORT overrides it. Call before S9xRemexInit. */
void S9xRemexSetPort(uint16 port);
/* Start the device unless its port is 0. Call once, after Memory.Init(). */
void S9xRemexInit(void);
/* The SD card folder (UTF-8), for the frontend to show the user: the one
   the running device serves, else the frontend's own (S9xRemexSetSDCard),
   which may not exist yet; empty if neither. */
const char *S9xRemexSDFolder(void);
void S9xRemexDeinit(void);

/* What the frontend does for the host's console control requests (REMEX.md
   section 15): $05 reset and $07 boot. The device thread queues a request,
   and S9xRemexPoll, called from the frontend's own thread, runs it there.
   Without a frontend the device does not offer them. */
struct S9xRemexFrontend
{
    /* Soft reset, as the frontend's Reset command. */
    void (*reset)(void);
    /* Open the ROM file at path (UTF-8), as the frontend's Open command,
       saving the current game's SRAM first. True if it loaded. */
    bool (*open_rom)(const char *path);
    /* Optional: make the frontend call S9xRemexPoll soon, from any thread
       (for a frontend that sleeps in its event loop while paused). */
    void (*wake)(void);
};
/* fe must stay valid. Call before S9xRemexInit, so that the first host's
   hello already offers $05 and $07; the device calls fe only from
   S9xRemexPoll. */
void S9xRemexSetFrontend(const S9xRemexFrontend *fe);
void S9xRemexPollSlow(void);

void S9xRemexEnterMainLoopSlow(void);
void S9xRemexLeaveMainLoopSlow(void);
void S9xRemexScanlineSlow(int32 master_cycles);
bool S9xRemexGetPPUSlow(uint16 addr, uint8 &byte);
bool S9xRemexSetPPUSlow(uint16 addr, uint8 byte);
uint16 S9xRemexNmiSlow(uint16 vector);
void S9xRemexResetSlow(void);

/* The emulator owns cart memory while it runs S9xMainLoop. These hand it to
   the device thread at points where emulation is not running. */
static inline void S9xRemexEnterMainLoop(void) { if (S9xRemexEnabled) S9xRemexEnterMainLoopSlow(); }
static inline void S9xRemexLeaveMainLoop(void) { if (S9xRemexEnabled) S9xRemexLeaveMainLoopSlow(); }

/* End of a scanline that lasted master_cycles: paces emulation to wall-clock
   time while a host is connected and lets the device access memory. */
static inline void S9xRemexScanline(int32 master_cycles) { if (S9xRemexEnabled) S9xRemexScanlineSlow(master_cycles); }

/* MAP_PPU accesses ($2000-$3FFF in banks $00-$3F/$80-$BF): the CMD space at
   $2A00-$2DFF, and $00F000-$00FFFF while the NMI exec hook runs. True if
   handled. */
static inline bool S9xRemexGetPPU(uint16 a, uint8 &b) { return S9xRemexEnabled && a >= 0x2A00 && (a < 0x2E00 || a >= 0xF000) && S9xRemexGetPPUSlow(a, b); }
static inline bool S9xRemexSetPPU(uint16 a, uint8 b) { return S9xRemexEnabled && a >= 0x2A00 && (a < 0x2E00 || a >= 0xF000) && S9xRemexSetPPUSlow(a, b); }

/* Native-mode NMI: the vector read from $FFEA, or the exec hook's $2C00. */
static inline uint16 S9xRemexNmi(uint16 vector) { return S9xRemexEnabled ? S9xRemexNmiSlow(vector) : vector; }

/* SNES reset: leaves the exec hook and restarts the hook hold-off. */
static inline void S9xRemexReset(void) { if (S9xRemexEnabled) S9xRemexResetSlow(); }

/* Run a queued console control request. Call often from the frontend's own
   thread, outside S9xMainLoop, also while paused or with no ROM loaded. */
static inline void S9xRemexPoll(void) { if (S9xRemexEnabled) S9xRemexPollSlow(); }

#else

static inline void S9xRemexEnterMainLoop(void) {}
static inline void S9xRemexLeaveMainLoop(void) {}
static inline void S9xRemexScanline(int32) {}
static inline bool S9xRemexGetPPU(uint16, uint8 &) { return false; }
static inline bool S9xRemexSetPPU(uint16, uint8) { return false; }
static inline uint16 S9xRemexNmi(uint16 vector) { return vector; }
static inline void S9xRemexReset(void) {}
static inline void S9xRemexPoll(void) {}

#endif

#endif
