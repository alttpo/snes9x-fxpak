/*****************************************************************************\
  FXPAK USB protocol v2 test device.

  Emulates the FXPAK's CDC serial port running USB protocol v2 (see the
  sd2snes firmware's src/USB_PROTOCOL_V2.md) over a pair of named pipes, with
  the timing of the USB full-speed bus and of the MCU's FPGA/SPI access to cart
  memory modelled, so a host sees roughly the data rates and latencies of the
  real device. See fxpak-usb2/README.md.

  Enabled by setting SNES9X_FXPAK_PIPE to a path prefix before starting snes9x.
\*****************************************************************************/

#ifndef FXPAK_USB2_H
#define FXPAK_USB2_H

#include "port.h"

#ifdef FXPAK_USB2

extern bool S9xFxpakUsb2Enabled;

/* Start the device if SNES9X_FXPAK_PIPE is set. Call once, after Memory.Init(). */
void S9xFxpakUsb2Init(void);
void S9xFxpakUsb2Deinit(void);

void S9xFxpakUsb2EnterMainLoopSlow(void);
void S9xFxpakUsb2LeaveMainLoopSlow(void);
void S9xFxpakUsb2ScanlineSlow(int32 master_cycles);
bool S9xFxpakUsb2GetPPUSlow(uint16 addr, uint8 &byte);
bool S9xFxpakUsb2SetPPUSlow(uint16 addr, uint8 byte);
uint16 S9xFxpakUsb2NmiSlow(uint16 vector);
void S9xFxpakUsb2ResetSlow(void);

/* The emulator owns cart memory while it runs S9xMainLoop. These hand it to
   the device thread at points where emulation is not running. */
static inline void S9xFxpakUsb2EnterMainLoop(void) { if (S9xFxpakUsb2Enabled) S9xFxpakUsb2EnterMainLoopSlow(); }
static inline void S9xFxpakUsb2LeaveMainLoop(void) { if (S9xFxpakUsb2Enabled) S9xFxpakUsb2LeaveMainLoopSlow(); }

/* End of a scanline that lasted master_cycles: paces emulation to wall-clock
   time while a host is connected and lets the device access memory. */
static inline void S9xFxpakUsb2Scanline(int32 master_cycles) { if (S9xFxpakUsb2Enabled) S9xFxpakUsb2ScanlineSlow(master_cycles); }

/* MAP_PPU accesses ($2000-$3FFF in banks $00-$3F/$80-$BF): the CMD space at
   $2A00-$2DFF, and $00F000-$00FFFF while the NMI exec hook runs. True if
   handled. */
static inline bool S9xFxpakUsb2GetPPU(uint16 a, uint8 &b) { return S9xFxpakUsb2Enabled && a >= 0x2A00 && (a < 0x2E00 || a >= 0xF000) && S9xFxpakUsb2GetPPUSlow(a, b); }
static inline bool S9xFxpakUsb2SetPPU(uint16 a, uint8 b) { return S9xFxpakUsb2Enabled && a >= 0x2A00 && (a < 0x2E00 || a >= 0xF000) && S9xFxpakUsb2SetPPUSlow(a, b); }

/* Native-mode NMI: the vector read from $FFEA, or the exec hook's $2C00. */
static inline uint16 S9xFxpakUsb2Nmi(uint16 vector) { return S9xFxpakUsb2Enabled ? S9xFxpakUsb2NmiSlow(vector) : vector; }

/* SNES reset: leaves the exec hook and restarts the hook hold-off. */
static inline void S9xFxpakUsb2Reset(void) { if (S9xFxpakUsb2Enabled) S9xFxpakUsb2ResetSlow(); }

#else

static inline void S9xFxpakUsb2EnterMainLoop(void) {}
static inline void S9xFxpakUsb2LeaveMainLoop(void) {}
static inline void S9xFxpakUsb2Scanline(int32) {}
static inline bool S9xFxpakUsb2GetPPU(uint16, uint8 &) { return false; }
static inline bool S9xFxpakUsb2SetPPU(uint16, uint8) { return false; }
static inline uint16 S9xFxpakUsb2Nmi(uint16 vector) { return vector; }
static inline void S9xFxpakUsb2Reset(void) {}

#endif

#endif
