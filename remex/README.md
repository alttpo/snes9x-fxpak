# Remex: snes9x as an emulated FXPAK

An emulated FXPAK serial port speaking Remex, the Retro Memory Extensions protocol (the sd2snes
firmware's `src/REMEX.md`), over a TCP connection on 127.0.0.1, so clients such as SNI can be
developed and tested without hardware. It builds into both the GTK and the Windows (win32) frontends.

## Use

Remex is on by default: snes9x listens on `127.0.0.1` port 24940, the port SNI looks for, from the
moment it starts, with or without a ROM loaded. A setting changes the port, and 0 turns Remex off:

| Frontend | Setting |
|---|---|
| GTK | `Port` in section `[Remex]` of `snes9x.conf` |
| win32 | `RemexPort` in section `[Settings\Win]` of `snes9x.conf` |

The environment variable `SNES9X_REMEX_PORT` overrides the setting, for example to run two
instances or to turn Remex off for one run:

    SNES9X_REMEX_PORT=24941 snes9x-gtk game.sfc
    SNES9X_REMEX_PORT=0 snes9x-gtk game.sfc

On Windows, `set SNES9X_REMEX_PORT=24941` before starting `snes9x.exe`. If the port is in use,
snes9x runs without Remex and says so on stderr.

The device listens on `127.0.0.1` only. The byte stream on a connection is exactly what flows over the FXPAK's CDC serial port:

| Serial port | TCP |
|---|---|
| open the port (assert DTR) | connect |
| close the port (drop DTR): resets everything | close the connection |
| CDC SEND_BREAK: resets everything | close the connection and connect again |

Only one connection is the open port at a time. Another connection waits, unread, until the
current one closes, and then becomes the open port. A waiting connection that closes is dropped
without any effect, so checking whether the port is listening does not disturb a session.

The sd2snes repo's `utils/remextest.py tcp:127.0.0.1:24940` runs the protocol checks against it.

## SD card (filesystem opcodes)

The filesystem opcodes `$60`–`$6F` (REMEX.md section 10) are served from a virtual SD card: a folder
in snes9x's own per-user storage, created the first time the device starts.

| Frontend | Card folder |
|---|---|
| GTK (Linux, macOS) | `remex-sd` in the config folder: `$XDG_CONFIG_HOME/snes9x/remex-sd`, or `~/.config/snes9x/remex-sd` |
| win32 | `remex-sd` in snes9x's folder, or `%APPDATA%\Snes9x\remex-sd` when snes9x's folder cannot be written |

Put the ROMs, MSU-1 files and anything else a host should see there. **File > Open Remex SD Card
Folder** opens it in the file manager (creating it if Remex is off and it does not exist yet).

The card holds at most 32 GiB of files by default. A setting changes that, in MiB:

| Frontend | Setting |
|---|---|
| GTK | `SDCardCapacityMiB` in section `[Remex]` of `snes9x.conf` |
| win32 | `RemexSDCardCapacityMiB` in section `[Settings\Win]` of `snes9x.conf` |

The capacity works as on a card of that size, in 32 KiB clusters:

- `$61` reports the capacity as the card's size, and as free what the folder's files leave of it.
  Every regular file in the folder counts, rounded up to whole clusters; folders count nothing.
  Free space is never more than the host volume has free.
- A `$6B` write that would grow the files past the capacity stops there with `DISK_FULL`, as on a
  full card. Overwriting, and growing within a file's last cluster, still work.
- With a capacity below what the folder already holds, the card reports no free space and files
  cannot grow. Nothing is deleted.
- The device counts the folder's files again for each `$61`, each open for writing, and before it
  refuses a write, so files copied in or removed by hand count from then on.

Two environment variables override this, for tests:

    SNES9X_REMEX_PORT=24940 SNES9X_REMEX_SD_ROOT=/tmp/card SNES9X_REMEX_SD_MIB=16 snes9x-gtk

`SNES9X_REMEX_SD_ROOT` serves another folder instead; it must exist, and is resolved once at startup
(it may be a link). `SNES9X_REMEX_SD_MIB` sets the capacity. If the folder cannot be used, the
filesystem is off: hello's `features` bit 0 is clear and `$60`–`$6F` answer `NOT_AVAILABLE`. The
device never falls back to another folder, such as the ROM's or the current one.

The device gives no access outside that folder (REMEX.md section 14.1). The code is in
`sandbox_fs.cpp`, apart from the protocol port so that it can be reviewed on its own:

- Every path is checked against the rules of section 10.3 before it is used: absolute, UTF-8,
  characters code page 1252 can represent, no `.` or `..` components, none of `"*:<>?\|` or
  control characters. That already excludes drive letters, `\` and alternate data streams.
- Paths are resolved one component at a time from the root folder, matching names case-insensitively
  as FAT does, also on a case-sensitive file system. Symbolic links, Windows junctions and other
  reparse points, FIFOs, devices and sockets are treated as missing: they are left out of listings,
  and a path through one gives `FR_NO_FILE` or `FR_NO_PATH`. Files are opened with `O_NOFOLLOW`
  where the platform has it.
- Windows device names (`CON`, `PRN`, `AUX`, `NUL`, `COM1`–`COM9`, `LPT1`–`LPT9`, with any extension
  and in any case) are `BAD_PATH` on every platform.
- `/` cannot be removed or renamed.

The device listens on 127.0.0.1 only, so any program that could connect to it already runs as the
user. Swapping folders for links while a request runs is not defended against beyond these checks.

## Console control and device information

REMEX.md section 15 (as section 14.2 describes it for an emulator):

- `$04` device information: the emulator's version, `snes9x (emulated FXPAK)`, and the loaded ROM's
  path inside the SD folder (or just its file name when it lies outside), or nothing with no ROM.
- `$05` reset: a soft reset, as the Reset menu command. `NOT_AVAILABLE` with no ROM loaded.
- `$06` return to the menu: not offered (hello `features` bit 3 clear); an emulator has no menu.
- `$07` boot: opens a ROM file from the SD folder through the same code as File > Open ROM Image
  (GTK) or File > Load Game (win32): the current game's SRAM is saved first, the new one's `.srm`
  is loaded, and the file goes into the recent files. It works with no ROM loaded too. If the load
  fails, there is no error dialog; the host gets `IO_ERROR`. Only while the filesystem is on.

The device thread cannot load ROMs or reset the SNES itself: it queues the request, and the
frontend runs it on its own thread from `S9xRemexPoll()`, which it calls from its idle loop (GTK) or
message loop (win32). A frontend registers how to do it with `S9xRemexSetFrontend()`. The device
answers after the frontend has acted, so requests that follow see the new state; if the frontend
does not pick the request up within 5 s (for example while a modal dialog is open), the answer is
`BUSY` and nothing happens. The frontend registers itself before `S9xRemexInit()`, so the first
hello already offers `$05` and `$07`.

FAT behaviour, so that hosts see what the FXPAK does:

- Names keep the case they were created with; a rename that changes only the case works.
- Files are limited to 4 GiB − 1; a larger file reports that size.
- Modification times are FAT local date and time, at 2-second resolution. A file written through a
  handle gets the current time when the handle is closed.
- Attributes: folder, archive, and read-only (on Windows also hidden and system). On macOS and Linux
  read-only is the owner's write permission; `$66` sets it there, and ignores hidden, system and
  archive.
- Locking among handles as FatFs's `_FS_LOCK`: many readers or one writer per file, and no removing
  or renaming an open file or folder (`FR_LOCKED`).
- Free space is the card's, as above, in 32 KiB clusters.
- Limits as the firmware plans them: 8 handles, 2 open files, 2 open folders, `max_path` 255,
  `max_io` 4096, `max_crc` 65536.
- While a game runs, at most one filesystem request per pass of the main loop.

Differences from the FXPAK:

- Names that are not valid path components (for example ones with characters outside code page
  1252, or ending with a dot) are left out of listings: there is no 8.3 short name to show instead.
  On macOS, names stored decomposed (an `e` followed by a combining accent) count as such names.
- Windows device names are refused, as above; the FXPAK allows them.
- The host may refuse what FAT allows, such as writing a file another program has open; that gives
  `FR_DENIED` or `FR_LOCKED`.
- MSU-1 is not emulated, so nothing answers `BUSY`.

SD card timing is not modelled unless set: `SNES9X_REMEX_SD_NS` is the time each filesystem request
(`$61`–`$6F`) takes on the card, and `SNES9X_REMEX_SD_BYTE_NS` the time per byte read, written or
checksummed. The MCU is blocked meanwhile, as on hardware; the USB interrupt runs.

`remextest.py tcp:127.0.0.1:24940 --fs --fs-root DIR` runs the filesystem checks, including links
that try to reach outside the folder DIR (the card folder). With a small card
(`SNES9X_REMEX_SD_MIB=16`), `--fs-full` also fills it and checks `DISK_FULL`, and that files put
into DIR count against the capacity. `sandbox_fs_test.cpp` tests the containment rules and the
capacity on their own (build instructions at its top).

`boot_test.py` tests the whole path from an empty card to a running game against snes9x-gtk: it
starts snes9x with no ROM and a new config folder, uploads a generated test ROM and its `.srm` to
the card, boots it with `$07`, and checks that the game runs, its `.srm` was loaded, it is in the
recent files, and that booting again saves the running game's SRAM first:

    python3 remex/boot_test.py [--snes9x gtk/build/snes9x-gtk]

It opens a window, so it needs a display. On a new config, snes9x-gtk on macOS stops at a modal
"Couldn't load display driver" dialog (OpenGL is the default); the test sets
`HardwareAcceleration = none` to avoid it.

## What is modelled

The device runs on its own thread in wall-clock time. The protocol code is a near line-for-line
port of the firmware's `remex.c`, running on the same rings (512 bytes in, 1 KiB out), endpoints,
flush and flow-control rules as `cdcuser.c`. So request ordering, watcher skipping when the transmit
ring is half full, the 1 s stall timeout and DTR resets behave as on hardware. Region reads go
straight into the transmit ring in pieces of at least 256 bytes (`CDC_TxReserve`/`CDC_TxCommit`), as
the firmware does since `9346d85`.

Watchers follow REMEX.md section 8.4 as of firmware `1ca93c8`: each watcher keeps the last `b` it
saw and fires when `b` changes to a matching value; watchers on the same `b` share one read per
pass, read again only when 16 ms of device time have passed since (when a frame may have been
missed); and the matching values `b` passed over since the last evaluation count as skips. So every
matching frame of a counter that goes up by 1 per frame is either delivered or counted in
`skipped`.

Timing defaults model the FXPAK Pro rev B (LPC1756), as measured on hardware (sd2snes
`src/REMEX-FS-HANDOFF.md` sections 8.1–8.4). The STM32F401 variant has not been measured.

| What | Default | Override |
|---|---|---|
| FPGA memory read, per byte (`FPGA_WAIT_RDY` per byte, plus the send path) | 1.8 µs | `SNES9X_REMEX_READ_NS` |
| FPGA memory write, per byte (not measured; same loop as reads) | 1.8 µs | `SNES9X_REMEX_WRITE_NS` |
| Starting a block access (`sram_readblock` + `set_mcu_addr`) | 7.3 µs | `SNES9X_REMEX_SETUP_NS` |
| USB full-speed bulk, 64-byte packets shared by both directions | 17 per ms (1.09 MB/s) | `SNES9X_REMEX_USB_PACKETS_PER_MS` |
| MCU time per packet in the USB interrupt (`USB_WriteEP` about 7 cycles/byte) | 5 µs | `SNES9X_REMEX_USB_IRQ_NS` |
| A host write on an idle bus waits for the next USB frame | off | `SNES9X_REMEX_USB_OUT_ALIGN_NS` (e.g. 1000000) |
| One pass of the game loop, besides USB and watchers | 50 µs | `SNES9X_REMEX_PASS_NS` |
| `sram_reliable()`, every 100 ms in the game loop and before each auto-save check | 3 ms | `SNES9X_REMEX_RELIABLE_NS` |
| CMD space (FPGA block RAM): setting the address | 600 ns | `SNES9X_REMEX_CMD_SETUP_NS` |
| CMD space, per byte | 500 ns | `SNES9X_REMEX_CMD_NS` |
| NMI hook hold-off after a SNES reset (`enable_hook_holdoff`) | 10 s | `SNES9X_REMEX_HOOK_HOLDOFF_MS` (0 = off) |

The game loop's other work is modelled too: the pass and `sram_reliable()` above, and every 260 ms
a CRC of up to 64 KiB of SRAM (at the read rate) for auto-save, plus an SD-card write stall (30 ms + 0.5 µs/byte) when the firmware
would save. `SNES9X_REMEX_AUTOSAVE=0` stands for `enable_autosave = false` in the config file.
With no game loaded the device runs the menu loop (one pass per 20 ms).

`$03` (sync SRAM) writes the game's real `.srm` file.

Measured with the defaults on macOS (ALTTP running), against the FXPAK Pro:

| | Emulator | FXPAK Pro |
|---|---|---|
| 16-byte read, one at a time | 0.27 ms per round trip | 0.24–0.28 ms |
| 100 pipelined 272-byte set reads | 495 KiB/s | |
| Pipelined 15 × 256-byte inline reads | 461 KiB/s | 466 KiB/s (before `9346d85`) |
| `k = 0` watcher, bytes per frame | 4 KiB: 99% of frames; 8 KiB: 94% | 8 KiB: every frame; 8.25 KiB: 97.5% |

Near the 8 KiB limit the emulator loses a few percent more frames than the hardware, to wall-clock
jitter on the host; those frames are reported in `skipped`. The device thread sleeps down to 1 ms
ahead of the wall clock, not to 0, so that the operating system oversleeping does not lose MCU time;
on macOS it also runs at the user-interactive QoS class, without which timers are coalesced by most
of a millisecond.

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
- MSU-1 (so `$03` and the filesystem opcodes never return `BUSY`), the reset button, and the shadow
  WRAM's snooping.
- The in-game hook at `$2A10` (button combos, WRAM cheats, savestates), and the FPGA's choice of
  NMI or IRQ for its hooks. The exec hook always uses NMI.

Logging goes to stderr. `SNES9X_REMEX_QUIET=1` silences it, and `SNES9X_REMEX_STATS=N` prints
throughput every N seconds.
