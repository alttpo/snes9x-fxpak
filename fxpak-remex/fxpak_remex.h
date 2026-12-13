/*****************************************************************************\
  Emulated FXPAK for the Remex (Retro Memory Extensions) protocol.

  Emulates the FXPAK's CDC serial port running Remex (see the sd2snes
  firmware's src/REMEX.md) over a TCP connection on 127.0.0.1, with
  the timing of the USB full-speed bus and of the MCU's FPGA/SPI access to cart
  memory modelled, so a host sees roughly the data rates and latencies of the
  real device. See fxpak-remex/README.md.

  Enabled by setting SNES9X_FXPAK_PORT to a TCP port number before starting
  snes9x. The filesystem opcodes are served from a virtual SD card: a folder
  in the frontend's per-user storage (S9xFxpakSetSDCard; sandbox_fs.h).
  SNES9X_FXPAK_SD_ROOT names another folder instead, and SNES9X_FXPAK_SD_MIB
  another capacity (for tests).
\*****************************************************************************/

#ifndef FXPAK_REMEX_H
#define FXPAK_REMEX_H

#include "port.h"

/* the SD card's capacity when the frontend sets none: 32 GiB */
#define S9X_FXPAK_SD_DEFAULT_MIB 32768

#ifdef FXPAK_REMEX

extern bool S9xFxpakEnabled;

/* The SD card: folder (UTF-8) is created on first use; the card holds at
   most capacity_mib MiB of files (0: S9X_FXPAK_SD_DEFAULT_MIB). Call before
   S9xFxpakInit. Without a folder, the filesystem is off unless
   SNES9X_FXPAK_SD_ROOT is set. */
void S9xFxpakSetSDCard(const char *folder, uint32 capacity_mib);
/* Start the device if SNES9X_FXPAK_PORT is set. Call once, after Memory.Init(). */
void S9xFxpakInit(void);
/* The folder the running device serves as its SD card (UTF-8), for the
   frontend to show the user; empty when the device or its filesystem is off. */
const char *S9xFxpakSDFolder(void);
void S9xFxpakDeinit(void);

/* What the frontend does for the host's console control requests (REMEX.md
   section 15): $05 reset and $07 boot. The device thread queues a request,
   and S9xFxpakPoll, called from the frontend's own thread, runs it there.
   Without a frontend the device does not offer them. */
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
/* fe must stay valid. Call after S9xFxpakInit. */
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
