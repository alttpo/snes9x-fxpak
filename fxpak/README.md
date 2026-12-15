# snes9x as an emulated FXPAK

An emulated FXPAK serial port over a TCP connection on 127.0.0.1, so clients such as SNI can be
developed and tested without hardware. It speaks the firmware's USB command protocol: the `USBA`
command blocks, and the extensions described in the sd2snes repo's `README.USB-Extensions.md`
(file opcodes `$10`–`$13`, SRAM control `$14`, watch sessions `$15`–`$18`). It builds into both the
GTK and the Windows (win32) frontends.

## Use

The device is on by default: snes9x listens on `127.0.0.1` port 24940, the port SNI's `fxpaktcp`
driver looks for, from the moment it starts, with or without a ROM loaded. A setting changes the
port, and 0 turns the device off:

| Frontend | Setting |
|---|---|
| GTK | `Port` in section `[FXPAK]` of `snes9x.conf` |
| win32 | `FxpakPort` in section `[Settings\Win]` of `snes9x.conf` |

The environment variable `SNES9X_FXPAK_PORT` overrides the setting, for example to run two
instances or to turn the device off for one run:

    SNES9X_FXPAK_PORT=24941 snes9x-gtk game.sfc
    SNES9X_FXPAK_PORT=0 snes9x-gtk game.sfc

On Windows, `set SNES9X_FXPAK_PORT=24941` before starting `snes9x.exe`. If the port is in use,
snes9x runs without the device and says so on stderr.

The device listens on `127.0.0.1` only. The byte stream on a connection is exactly what flows over
the FXPAK's CDC serial port:

| Serial port | TCP |
|---|---|
| open the port (assert DTR) | connect |
| close the port (drop DTR): resets all command state | close the connection |

Only one connection is the open port at a time. Another connection waits, unread, until the
current one closes, and then becomes the open port. A waiting connection that closes is dropped
without any effect, so checking whether the port is listening does not disturb a session.

The sd2snes repo's `utils/usbtest.py` runs its checks against the emulator as against hardware,
through a pyserial URL:

    python3 utils/usbtest.py --port socket://127.0.0.1:24940 info fs upload reject sram latency hatch
    python3 utils/usbtest.py --port socket://127.0.0.1:24940 --scratch 0xF00000 multi
    python3 utils/usbtest.py --port socket://127.0.0.1:24940 watch watch16

`multi` needs `--scratch` outside the WRAM shadow, which the emulator does not let hosts write (see
the address map). `watch` and `watch16` need a game that counts frames at `$F5001A`, as the test
ROM of `boot_test.py --serve` does (below).

## The protocol

The protocol code is a close port of the firmware's `usbinterface.c` and `usbext.c`, so hosts see
what the FXPAK does, down to its quirks:

- Commands are 512-byte blocks; VGET, VPUT and the watch opcodes `$16`–`$18` with EXT are 64
  bytes. A block that does not begin with `USBA` is dropped.
- A legacy PUT or VPUT of 0 bytes still takes one data block.
- A legacy GET or VGET of 0 bytes, a GET of an empty file or of a file that cannot be opened, and
  a VGET or VPUT of the file space leave the device waiting until the port closes, as the firmware
  does. `usbtest.py hatch` checks that hosts recover by closing the port.
- LS lists `.` and `..` in every folder but the root, as FatFs does.
- Names are code page 1252 bytes; paths may be relative to the root, and may contain `.` and `..`.
- Watch sessions follow the spec: records packed with EXT, else padded to the data block size;
  watchers on the same `b` share one read per pass; a watcher whose event finds the host still
  behind (records not taken for 2 ms) counts a skip; a host that takes no record for 1 s ends
  the session.

Differences from the FXPAK, where an emulator has nothing to do:

- MENU_RESET answers error 1: an emulator has no menu.
- STREAM (MSU-1 streaming) answers error 1, and the MSU-1 space reads as zeros; MSU-1 is not
  emulated. The config space reads as zeros; GET of the CFG space answers error 1 (no such key).
- TIME is accepted and ignored: snes9x has no FXPAK clock to set.
- BOOT opens the ROM through the frontend (below). The firmware does not report a failed load; the
  emulator answers error 1 when the file is missing or does not load. With ONLYRESET it does
  nothing; SKIPRESET cannot hold the SNES in reset, so the game starts at once.
- RESET is the frontend's soft reset, after the response. POWER_CYCLE resets the game and closes
  the connection, as the FXPAK drops off USB when it restarts.
- INFO reports firmware version `$31554D45`, version string `snes9x <version>`, device name
  `snes9x (emulated FXPAK)`, no FPGA features and no configuration switches. The ROM file name is
  the game's path inside the SD folder (or just its file name when it lies outside), and the menu's
  `/sd2snes/m3nu.bin` with no game.

## SD card

The file commands are served from a virtual SD card: a folder in snes9x's own per-user storage,
created the first time the device starts.

| Frontend | Card folder |
|---|---|
| GTK (Linux, macOS) | `fxpak-sd` in the config folder: `$XDG_CONFIG_HOME/snes9x/fxpak-sd`, or `~/.config/snes9x/fxpak-sd` |
| win32 | `fxpak-sd` in snes9x's folder, or `%APPDATA%\Snes9x\fxpak-sd` when snes9x's folder cannot be written |

Put the ROMs and anything else a host should see there. **File > Open FXPAK SD Card Folder** opens
it in the file manager (creating it if the device is off and it does not exist yet).

The card holds at most 32 GiB of files by default. A setting changes that, in MiB:

| Frontend | Setting |
|---|---|
| GTK | `SDCardCapacityMiB` in section `[FXPAK]` of `snes9x.conf` |
| win32 | `FxpakSDCardCapacityMiB` in section `[Settings\Win]` of `snes9x.conf` |

The capacity works as on a card of that size, in 32 KiB clusters:

- STAT with EXT reports the capacity as the card's size, and as free what the folder's files leave
  of it. Every regular file in the folder counts, rounded up to whole clusters; folders count
  nothing. Free space is never more than the host volume has free.
- A write that would grow the files past the capacity stops there, as on a full card: the legacy
  PUT and PUT+EXT discard the rest of their data. Overwriting, and growing within a file's last
  cluster, still work.
- With a capacity below what the folder already holds, the card reports no free space and files
  cannot grow. Nothing is deleted.
- The device counts the folder's files again for each STAT with EXT, each open for writing, and
  before it refuses a write, so files copied in or removed by hand count from then on.

Two environment variables override this, for tests:

    SNES9X_FXPAK_PORT=24940 SNES9X_FXPAK_SD_ROOT=/tmp/card SNES9X_FXPAK_SD_MIB=16 snes9x-gtk

`SNES9X_FXPAK_SD_ROOT` serves another folder instead; it must exist, and is resolved once at startup
(it may be a link). `SNES9X_FXPAK_SD_MIB` sets the capacity. If the folder cannot be used, the
device has no card: file commands fail with `FR_NOT_READY` (or error 1 for the legacy ones). The
device never falls back to another folder, such as the ROM's or the current one.

The device gives no access outside that folder. The code is in `sandbox_fs.cpp`, apart from the
protocol port so that it can be reviewed on its own:

- `.` and `..` are resolved first, and `..` never leaves the root. The result is checked before it
  is used: characters code page 1252 can represent, none of `"*:<>?\|` or control characters. That
  already excludes drive letters, `\` and alternate data streams.
- Paths are resolved one component at a time from the root folder, matching names case-insensitively
  as FAT does, also on a case-sensitive file system. Symbolic links, Windows junctions and other
  reparse points, FIFOs, devices and sockets are treated as missing: they are left out of listings,
  and a path through one gives `FR_NO_FILE` or `FR_NO_PATH`. Files are opened with `O_NOFOLLOW`
  where the platform has it.
- Windows device names (`CON`, `PRN`, `AUX`, `NUL`, `COM1`–`COM9`, `LPT1`–`LPT9`, with any extension
  and in any case) are `FR_INVALID_NAME` on every platform.
- `/` cannot be removed or renamed, and a folder cannot be moved into itself.

The device listens on 127.0.0.1 only, so any program that could connect to it already runs as the
user. Swapping folders for links while a request runs is not defended against beyond these checks.

FAT behaviour, so that hosts see what the FXPAK does:

- Names keep the case they were created with. A rename to the same entry, also in another case,
  gives `FR_EXIST`, as with the firmware's FatFs.
- Files are limited to 4 GiB − 1; a larger file reports that size.
- Modification times are FAT local date and time, at 2-second resolution. A file written through a
  handle gets the current time when the handle is closed.
- Attributes: folder, archive, and read-only (on Windows also hidden and system). On macOS and Linux
  read-only is the owner's write permission; SETINFO sets it there, and ignores hidden, system and
  archive.
- Opening a folder as a file gives `FR_NO_FILE`; locking among open files as FatFs's `_FS_LOCK`.

Differences from the FXPAK:

- Names that are not valid on the card (for example ones with characters outside code page 1252,
  or ending with a dot) are left out of listings: there is no 8.3 short name to show instead. On
  macOS, names stored decomposed (an `e` followed by a combining accent) count as such names.
- Windows device names are refused, as above; the FXPAK allows them.
- The host may refuse what FAT allows, such as writing a file another program has open; that gives
  `FR_DENIED` or `FR_LOCKED`.
- MSU-1 is not emulated, so SRAM sync never answers BUSY.

SD card timing is not modelled unless set: `SNES9X_FXPAK_SD_NS` is the time each file command takes
on the card, and `SNES9X_FXPAK_SD_BYTE_NS` the time per byte read, written or checksummed. The MCU
is blocked meanwhile, as on hardware; the USB interrupt runs.

`sandbox_fs_test.cpp` tests the containment rules and the capacity on their own (build
instructions at its top).

## Booting, reset and SRAM

The device thread cannot load ROMs or reset the SNES itself: it queues the request, and the
frontend runs it on its own thread from `S9xFxpakPoll()`, which it calls from its idle loop (GTK)
or message loop (win32). A frontend registers how to do it with `S9xFxpakSetFrontend()`.

- BOOT opens a ROM file from the SD folder through the same code as File > Open ROM Image (GTK)
  or File > Load Game (win32): the current game's SRAM is saved first, the new one's `.srm` is
  loaded, and the file goes into the recent files. It works with no ROM loaded too. If the load
  fails there is no error dialog; the host gets error 1.
- RESET and POWER_CYCLE: a soft reset, as the Reset menu command, when a game runs.

The device answers BOOT after the frontend has acted, so requests that follow see the new state;
if the frontend does not pick the request up within 5 s (for example while a modal dialog is open),
BOOT answers error 1 and nothing happens.

SRAM control (`$14`) overrides the firmware's auto-save, which the device models (below);
`SNES9X_FXPAK_AUTOSAVE=0` stands for `enable_autosave = false` in the firmware's config file. Mode
3 (save now) writes the game's real `.srm` file.

`boot_test.py` tests the whole path from an empty card to a running game against snes9x-gtk: it
starts snes9x with no ROM and a new config folder, uploads a generated test ROM and its `.srm` to
the card, boots it, and checks that the game runs, its `.srm` was loaded, it is in the recent
files, that booting again saves the running game's SRAM first, and that the NMI exec hook runs code
written to the CMD space:

    python3 fxpak/boot_test.py [--snes9x gtk/build/snes9x-gtk]

With `--serve [--port N]` it then leaves snes9x running the test ROM, whose NMI handler counts
frames at `$F5001A`, for `usbtest.py` or a host under development. It opens a window, so it needs
a display. On a new config, snes9x-gtk on macOS stops at a modal "Couldn't load display driver"
dialog (OpenGL is the default); the test sets `HardwareAcceleration = none` to avoid it.

## What is modelled

The device runs on its own thread in wall-clock time, on the same rings (512 bytes in, 1 KiB out),
endpoints, flush and flow-control rules as the firmware's `cdcuser.c`. Memory reads go straight
into the transmit ring (`CDC_TxReserve`/`CDC_TxCommit`), as the firmware does.

Watchers sample `b` every scanline as well as once per pass, so a counter that changes to a
matching value and on again within a pass is still seen; every matching frame of a counter that
goes up by 1 per frame is either delivered or counted in `skipped`.

Timing defaults model the FXPAK Pro rev B (LPC1756), as measured on hardware. The STM32F401
variant has not been measured.

| What | Default | Override |
|---|---|---|
| FPGA memory read, per byte (`FPGA_WAIT_RDY` per byte, plus the send path) | 1.8 µs | `SNES9X_FXPAK_READ_NS` |
| FPGA memory write, per byte (not measured; same loop as reads) | 1.8 µs | `SNES9X_FXPAK_WRITE_NS` |
| Starting a block access (`sram_readblock` + `set_mcu_addr`) | 7.3 µs | `SNES9X_FXPAK_SETUP_NS` |
| USB full-speed bulk, 64-byte packets shared by both directions | 17 per ms (1.09 MB/s) | `SNES9X_FXPAK_USB_PACKETS_PER_MS` |
| MCU time per packet in the USB interrupt (`USB_WriteEP` about 7 cycles/byte) | 5 µs | `SNES9X_FXPAK_USB_IRQ_NS` |
| A host write on an idle bus waits for the next USB frame | off | `SNES9X_FXPAK_USB_OUT_ALIGN_NS` (e.g. 1000000) |
| One pass of the game loop, besides USB and watchers | 50 µs | `SNES9X_FXPAK_PASS_NS` |
| `sram_reliable()`, every 100 ms in the game loop and before each auto-save check | 3 ms | `SNES9X_FXPAK_RELIABLE_NS` |
| CMD space (FPGA block RAM): setting the address | 600 ns | `SNES9X_FXPAK_CMD_SETUP_NS` |
| CMD space, per byte | 500 ns | `SNES9X_FXPAK_CMD_NS` |
| NMI hook hold-off after a SNES reset (`enable_hook_holdoff`) | 10 s | `SNES9X_FXPAK_HOOK_HOLDOFF_MS` (0 = off) |

The game loop's other work is modelled too: the pass and `sram_reliable()` above, and every 260 ms
a CRC of up to 64 KiB of SRAM (at the read rate) for auto-save, plus an SD-card write stall (30 ms
+ 0.5 µs/byte) when the firmware would save. With no game loaded the device runs the menu loop
(one pass per 20 ms).

Measured with the defaults on macOS with `usbtest.py`:

| | Emulator |
|---|---|
| WATCH_GET of 16 bytes in a session, round trip | 0.5–0.6 ms (512-byte command), 0.2–0.3 ms (64-byte) |
| Legacy GET of 16 bytes, round trip | 1.5 ms |
| Watcher with reads, every frame | 8 KiB: every frame; 9 KiB: 80% (about 480 KB/s) |
| PUT+EXT of 256 KiB to the card | 1.3 MB/s |

The device thread sleeps down to 1 ms ahead of the wall clock, not to 0, so that the operating
system oversleeping does not lose MCU time; on macOS it also runs at the user-interactive QoS
class, without which timers are coalesced by most of a millisecond.

## Emulation pacing

Normally snes9x emulates a frame in a burst and then sleeps. While a host is connected (and turbo
is off), emulation is paced per scanline to the wall clock, so memory the device reads, and the
counter bytes watchers poll, change at the right moments relative to the USB traffic. The emulator
owns cart memory while it executes SNES code; the device takes it at scanline boundaries, or while
the emulator sleeps.

## Address map

| FXPAK address | Emulator memory |
|---|---|
| `$000000`–`$DFFFFF` | ROM (`Memory.ROM`, up to the ROM's size) |
| `$E00000`–`$E7FFFF` | SRAM (`Memory.SRAM`) |
| `$F50000`–`$F6FFFF` | WRAM, read only: writes are dropped. On hardware they reach only the shadow copy, never WRAM, but they would read back. Hosts write WRAM through the exec hook. |
| anything else | plain memory, zero until written |

## CMD space and the NMI exec hook

The CMD space (`$2A00`–`$2DFF`) is a 1 KiB array standing in for the FPGA's snescmd RAM. Nothing
else fills it: the firmware's in-game hook and menu mailboxes are not there, so it reads as zeros
apart from what a host writes. CLRX writes `RTS` to the WRAM cheats routine at `$2AD8`, and SETX
copies code into `$2C00` as the firmware's `usbint_handler_exe` does.

The NMI exec hook is emulated as the FPGA does it (`cheat.v`):

- While `$2C00` is non-zero, a native-mode NMI goes to `$2C00` instead of the game's handler,
  after the hold-off above. A host should write the routine's first byte last.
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

- MSU-1, the reset button, and the shadow WRAM's snooping.
- The in-game hook at `$2A10` (button combos, WRAM cheats, savestates), and the FPGA's choice of
  NMI or IRQ for its hooks. The exec hook always uses NMI.

Logging goes to stderr. `SNES9X_FXPAK_QUIET=1` silences it, and `SNES9X_FXPAK_STATS=N` prints
throughput every N seconds.
