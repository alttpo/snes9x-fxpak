/*****************************************************************************\
  FXPAK: snes9x as an emulated FXPAK.

  Emulates the FXPAK's CDC serial port running the firmware's USB command
  protocol (the USBA blocks of the sd2snes firmware's src/usbinterface.c) with
  its extensions (README.USB-Extensions.md: file opcodes, SRAM control, watch
  sessions), over a TCP connection on 127.0.0.1. The timing of the USB
  full-speed bus and of the MCU's FPGA/SPI access to cart memory is modelled,
  so a host sees roughly the data rates and latencies of the real device. See
  fxpak/README.md.

  On by default: the frontend sets the port (S9xFxpakSetPort; snes9x's
  setting, 24940 unless changed), and SNES9X_FXPAK_PORT overrides it (0:
  off). The file opcodes are served from a virtual SD card: a folder in the
  frontend's per-user storage (S9xFxpakSetSDCard; sandbox_fs.h).
  SNES9X_FXPAK_SD_ROOT names another folder instead, and SNES9X_FXPAK_SD_MIB
  another capacity (for tests).
\*****************************************************************************/

#ifndef S9X_FXPAK_H
#define S9X_FXPAK_H

#include "port.h"

/* the SD card's capacity when the frontend sets none: 32 GiB */
#define S9X_FXPAK_SD_DEFAULT_MIB 32768
/* the TCP port hosts such as SNI look for */
#define S9X_FXPAK_DEFAULT_PORT 24940

#ifdef FXPAK_SUPPORT

extern bool S9xFxpakEnabled;

/* The SD card: folder (UTF-8) is created on first use; the card holds at
   most capacity_mib MiB of files (0: S9X_FXPAK_SD_DEFAULT_MIB). Call before
   S9xFxpakInit. Without a folder, the filesystem is off unless
   SNES9X_FXPAK_SD_ROOT is set. */
void S9xFxpakSetSDCard(const char *folder, uint32 capacity_mib);
/* The TCP port to listen on (127.0.0.1); 0, the default, is off.
   SNES9X_FXPAK_PORT overrides it. Call before S9xFxpakInit. */
void S9xFxpakSetPort(uint16 port);
/* Start the device unless its port is 0. Call once, after Memory.Init(). */
void S9xFxpakInit(void);
/* The SD card folder (UTF-8), for the frontend to show the user: the one
   the running device serves, else the frontend's own (S9xFxpakSetSDCard),
   which may not exist yet; empty if neither. */
const char *S9xFxpakSDFolder(void);
void S9xFxpakDeinit(void);

/* What the frontend does for the host's console control commands: RESET
   (and POWER_CYCLE) and BOOT. The device thread queues a request, and
   S9xFxpakPoll, called from the frontend's own thread, runs it there.
   Without a frontend the device answers them with an error. */
struct S9xFxpakFrontend
{
    /* Soft reset, as the frontend's Reset command. */
    void (*reset)(void);
    /* Open the ROM file at path (UTF-8), as the frontend's Open command,
       saving the current game's SRAM first. True if it loaded. */
    bool (*open_rom)(const char *path);
    /* Optional: make the frontend call S9xFxpakPoll soon, from any thread
       (for a frontend that sleeps in its event loop while paused). */
    void (*wake)(void);
};
/* fe must stay valid. Call before S9xFxpakInit; the device calls fe only
   from S9xFxpakPoll. */
void S9xFxpakSetFrontend(const S9xFxpakFrontend *fe);
void S9xFxpakPollSlow(void);

void S9xFxpakEnterMainLoopSlow(void);
void S9xFxpakLeaveMainLoopSlow(void);
void S9xFxpakScanlineSlow(int32 master_cycles);
bool S9xFxpakGetPPUSlow(uint16 addr, uint8 &byte);
bool S9xFxpakSetPPUSlow(uint16 addr, uint8 byte);
uint16 S9xFxpakNmiSlow(uint16 vector);
void S9xFxpakResetSlow(void);

/* The emulator owns cart memory while it runs S9xMainLoop. These hand it to
   the device thread at points where emulation is not running. */
static inline void S9xFxpakEnterMainLoop(void) { if (S9xFxpakEnabled) S9xFxpakEnterMainLoopSlow(); }
static inline void S9xFxpakLeaveMainLoop(void) { if (S9xFxpakEnabled) S9xFxpakLeaveMainLoopSlow(); }

/* End of a scanline that lasted master_cycles: paces emulation to wall-clock
   time while a host is connected and lets the device access memory. */
static inline void S9xFxpakScanline(int32 master_cycles) { if (S9xFxpakEnabled) S9xFxpakScanlineSlow(master_cycles); }

/* MAP_PPU accesses ($2000-$3FFF in banks $00-$3F/$80-$BF): the CMD space at
   $2A00-$2DFF, and $00F000-$00FFFF while the NMI exec hook runs. True if
   handled. */
static inline bool S9xFxpakGetPPU(uint16 a, uint8 &b) { return S9xFxpakEnabled && a >= 0x2A00 && (a < 0x2E00 || a >= 0xF000) && S9xFxpakGetPPUSlow(a, b); }
static inline bool S9xFxpakSetPPU(uint16 a, uint8 b) { return S9xFxpakEnabled && a >= 0x2A00 && (a < 0x2E00 || a >= 0xF000) && S9xFxpakSetPPUSlow(a, b); }

/* Native-mode NMI: the vector read from $FFEA, or the exec hook's $2C00. */
static inline uint16 S9xFxpakNmi(uint16 vector) { return S9xFxpakEnabled ? S9xFxpakNmiSlow(vector) : vector; }

/* SNES reset: leaves the exec hook and restarts the hook hold-off. */
static inline void S9xFxpakReset(void) { if (S9xFxpakEnabled) S9xFxpakResetSlow(); }

/* Run a queued console control request. Call often from the frontend's own
   thread, outside S9xMainLoop, also while paused or with no ROM loaded. */
static inline void S9xFxpakPoll(void) { if (S9xFxpakEnabled) S9xFxpakPollSlow(); }

#else

static inline void S9xFxpakEnterMainLoop(void) {}
static inline void S9xFxpakLeaveMainLoop(void) {}
static inline void S9xFxpakScanline(int32) {}
static inline bool S9xFxpakGetPPU(uint16, uint8 &) { return false; }
static inline bool S9xFxpakSetPPU(uint16, uint8) { return false; }
static inline uint16 S9xFxpakNmi(uint16 vector) { return vector; }
static inline void S9xFxpakReset(void) {}
static inline void S9xFxpakPoll(void) {}

#endif

#endif
