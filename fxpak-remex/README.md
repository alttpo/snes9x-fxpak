# Emulated FXPAK for the Remex protocol

An emulated FXPAK serial port speaking Remex, the Retro Memory Extensions protocol (the sd2snes
firmware's `src/REMEX.md`), over a TCP connection on 127.0.0.1, so clients such as SNI can be
developed and tested without hardware. It builds into both the GTK and the Windows (win32) frontends.

## Use

    SNES9X_FXPAK_PORT=24940 snes9x-gtk game.sfc

On Windows, set the variable before starting `snes9x.exe`:

    set SNES9X_FXPAK_PORT=24940
    snes9x.exe game.sfc

The device listens on `127.0.0.1` only, at the given port (24940 is the port SNI looks for by
default). The byte stream on a connection is exactly what flows over the FXPAK's CDC serial port:

| Serial port | TCP |
|---|---|
| open the port (assert DTR) | connect |
| close the port (drop DTR): resets everything | close the connection |
| CDC SEND_BREAK: resets everything | close the connection and connect again |

Only one connection is the open port at a time. Another connection waits, unread, until the
current one closes, and then becomes the open port. A waiting connection that closes is dropped
without any effect, so checking whether the port is listening does not disturb a session.

The sd2snes repo's `utils/remextest.py tcp:127.0.0.1:24940` runs the protocol checks against it.

## What is modelled

The device runs on its own thread in wall-clock time. The protocol code is a near line-for-line
port of the firmware's `remex.c`, running on the same rings (512 bytes in, 1 KiB out), endpoints,
flush and flow-control rules as `cdcuser.c`. So request ordering, watcher skipping when the transmit
ring is half full, the 1 s stall timeout and DTR resets behave as on hardware.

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

- Legacy protocol commands, apart from the Remex escape. Any other legacy command block gets a
  legacy error response.
- MSU-1 (so `$03` never returns `BUSY`), the reset button, and the shadow WRAM's snooping.
- The in-game hook at `$2A10` (button combos, WRAM cheats, savestates), and the FPGA's choice of
  NMI or IRQ for its hooks. The exec hook always uses NMI.

Logging goes to stderr. `SNES9X_FXPAK_QUIET=1` silences it, and `SNES9X_FXPAK_STATS=N` prints
throughput every N seconds.
