# FXPAK USB protocol v2 test device

An emulated FXPAK serial port for the GTK build, speaking USB protocol v2 (the sd2snes firmware's
`src/USB_PROTOCOL_V2.md`) over named pipes, so clients such as SNI can be developed and tested
without hardware.

## Use

    SNES9X_FXPAK_PIPE=/tmp/fxpak snes9x-gtk game.sfc

This creates three FIFOs:

| Path | Direction | Role |
|---|---|---|
| `/tmp/fxpak.in` | host writes | the CDC OUT endpoint |
| `/tmp/fxpak.out` | host reads | the CDC IN endpoint |
| `/tmp/fxpak.ctl` | host writes | `break`, `break on`, `break off` (CDC SEND_BREAK), one per line |

Opening `.in` for writing is "opening the port"; closing it is dropping DTR, and resets everything.
A host should open `.out` for reading (non-blocking) before it opens `.in`.

The sd2snes repo's `utils/usbv2test.py pipe:/tmp/fxpak` runs the protocol checks against it.

## What is modelled

The device runs on its own thread in wall-clock time. The protocol code is a near line-for-line
port of the firmware's `usbproto2.c`, running on the same rings (512 bytes in, 1 KiB out), endpoints,
flush and flow-control rules as `cdcuser.c`. So request ordering, watcher skipping when the transmit
ring is half full, the 1 s stall timeout and BREAK/DTR resets behave as on hardware.

Timing (defaults; FXPAK Pro, STM32F401):

| What | Default | Override |
|---|---|---|
| FPGA memory read, per byte | 750 ns | `SNES9X_FXPAK_READ_NS` |
| FPGA memory write, per byte | 750 ns | `SNES9X_FXPAK_WRITE_NS` |
| Starting a block access (`set_mcu_addr` + command) | 2.5 µs | `SNES9X_FXPAK_SETUP_NS` |
| USB full-speed bulk, 64-byte packets shared by both directions | 17 per ms (1.09 MB/s) | `SNES9X_FXPAK_USB_PACKETS_PER_MS` |
| MCU time per packet in the USB interrupt | 1.5 µs | `SNES9X_FXPAK_USB_IRQ_NS` |
| A host write on an idle bus waits for the next USB frame | 1 ms | `SNES9X_FXPAK_USB_OUT_ALIGN_NS` (0 = off) |
| CMD space (FPGA block RAM): setting the address | 600 ns | `SNES9X_FXPAK_CMD_SETUP_NS` |
| CMD space, per byte | 500 ns | `SNES9X_FXPAK_CMD_NS` |
| NMI hook hold-off after a SNES reset (`enable_hook_holdoff`) | 10 s | `SNES9X_FXPAK_HOOK_HOLDOFF_MS` (0 = off) |

The game loop's other work is modelled too: about 10 µs per pass, and every 260 ms a CRC of up to
64 KiB of SRAM for auto-save, plus an SD-card write stall (30 ms + 0.5 µs/byte) when the firmware
would save. `SNES9X_FXPAK_AUTOSAVE=0` stands for `enable_autosave = false` in the config file.
With no game loaded the device runs the menu loop (one pass per 20 ms).

`$03` (sync SRAM) writes the game's real `.srm` file.

Measured with the defaults: about 965 KiB/s for pipelined bulk reads, and 1.0 ms per round trip
for one small read at a time.

## Emulation pacing

Normally snes9x emulates a frame in a burst and then sleeps. While a host has `.in` open (and turbo
is off), emulation is paced per scanline to the wall clock, so memory the device reads, and the
counter bytes watchers poll, change at the right moments relative to the USB traffic. The emulator
owns cart memory while it executes SNES code; the device takes it at scanline boundaries, or while
the emulator sleeps.

## Address map

| FXPAK address | Emulator memory |
|---|---|
| `$000000`–`$DFFFFF` | ROM (`Memory.ROM`, up to the ROM's size) |
| `$E00000`–`$E7FFFF` | SRAM (`Memory.SRAM`) |
| `$F50000`–`$F6FFFF` | WRAM, read only: writes are dropped. On hardware they reach only the shadow copy, never WRAM, but they would read back. |
| anything else | plain memory, zero until written |

## CMD space and the NMI exec hook

`$50`/`$51` read and write a 1 KiB array standing in for the FPGA's snescmd RAM (`$2A00`–`$2DFF`).
Nothing fills it: the firmware's in-game hook, WRAM cheats and menu mailboxes are not there, so it
reads as zeros apart from what a host writes.

The NMI exec hook is emulated as the FPGA does it (`cheat.v`):

- While `$2C00` is non-zero, a native-mode NMI goes to `$2C00` instead of the game's handler,
  after the hold-off above.
- While the routine runs, the SNES can read and write the CMD space, and banks `$C0`–`$FF` map to
  FXPAK memory (the address map above; the WRAM shadow is read only there too).
- The routine's `jmp ($FFEA)` ends the hook, and the CPU continues into the game's NMI handler.
  An NMI vector fetch also ends it, so an NMI arriving while the routine still runs goes to the
  game. On hardware it would not.
- A SNES write of `$85` to `$2A00` from inside the routine turns the hook off for 10 s.
- `$2BB2` bits 0 and 1 give the SNES access to the CMD space outside the hook. Bits 2 to 5 (banks
  `$E0`–`$FF`) are not emulated.

The SNES sees `$2A00`–`$2DFF` and `$00F000`–`$00FFFF` (while the hook runs) through `S9xGetPPU`
and `S9xSetPPU`. Banks `$C0`–`$FF` are mapped by swapping `Memory.Map`/`WriteMap` entries on entry
and exit.

## Not emulated

- Legacy protocol commands, apart from the v2 escape. Any other legacy command block gets a
  legacy error response.
- MSU-1 (so `$03` never returns `BUSY`), the reset button, and the shadow WRAM's snooping.
- The in-game hook at `$2A10` (button combos, WRAM cheats, savestates), and the FPGA's choice of
  NMI or IRQ for its hooks. The exec hook always uses NMI.

Logging goes to stderr. `SNES9X_FXPAK_QUIET=1` silences it, and `SNES9X_FXPAK_STATS=N` prints
throughput every N seconds.
