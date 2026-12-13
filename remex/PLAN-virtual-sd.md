# Planned: a virtual SD card in snes9x's own storage

Status: implemented (2026-12-13); README.md "SD card" describes the result. Decisions taken on the
open points: `SNES9X_REMEX_SD_ROOT` stays as an override, and `SNES9X_REMEX_SD_MIB` overrides the
capacity, both for tests; folders take no clusters (as remexsim); the used space is counted again on
each `$61`, each open for writing and before a write is refused, rather than kept only
incrementally, so files the user copies in count; win32 picks `%APPDATA%\Snes9x` when it cannot
create a folder in snes9x's own.

Today the emulated FXPAK (now named Remex in snes9x) serves the filesystem opcodes (`$60`–`$6F`, and `$07` boot) from whatever
folder `SNES9X_REMEX_SD_ROOT` names, and reports the host volume's free space. Rework this so the
emulator has its own virtual SD card:

- **Where.** A folder in snes9x's per-user storage, created on first use, instead of a folder the
  user points at:
  - GTK (Linux, macOS): under the config folder `get_config_dir()` returns
    (`$XDG_CONFIG_HOME/snes9x` or `~/.config/snes9x`), for example `.../snes9x/remex-sd/`.
  - win32: under snes9x's own folder (`S9xGetDirectoryT(DEFAULT_DIR)`), or `%APPDATA%\Snes9x` if
    the program folder is not writable; for example `...\remex-sd\`.
  Decide whether `SNES9X_REMEX_SD_ROOT` stays as an override (useful for tests).
- **Size limit.** The card holds at most a configured capacity, default **32 GiB** (32768 MiB),
  enough for every ROM plus some MSU-1 tracks. A snes9x setting (in `snes9x.conf` for GTK, the
  registry/ini for win32) changes it in MiB, larger or smaller.
  - `$61` reports the capacity as the card size: `total` = capacity / 32 KiB clusters, `free` =
    total minus the clusters the card's files use (each file rounded up to whole clusters, as
    remexsim counts it), and never more than the host volume's real free space.
  - Writes (`$6B`, and `$6C` growing a file) that would pass the capacity stop with `DISK_FULL`,
    as on a full FXPAK card.
  - Lowering the limit below what is stored: the card reports 0 free and refuses growth; nothing is
    deleted.
- **Containment** stays as `sandbox_fs` does it (REMEX.md section 14.1): the folder is the root,
  links and special files are invisible.
- **Spec.** Update REMEX.md section 14.1 (where the folder comes from, the capacity rule) and the
  README's "SD card" section; remextest's `--fs-root` and the disk-full tests should cover the limit
  (set it small).
- **Frontends.** A way to open the card folder from the GUI (so the user can copy ROMs in) would
  help, since it is no longer a folder they chose.
