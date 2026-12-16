#!/usr/bin/env python3
"""End-to-end test of the emulated FXPAK's SD card and BOOT, against a real snes9x-gtk:

  1. start snes9x-gtk with no ROM, the FXPAK device on a free port, and a new config folder, so its
     virtual SD card starts empty;
  2. upload a small generated test ROM, and a .srm for it, to the card with PUT;
  3. boot the ROM with BOOT;
  4. check that this did what File > Open ROM Image does: the ROM runs, its .srm was loaded, it is in
     the recent files, and booting again saves the running game's SRAM first;
  5. run code through the NMI exec hook, written to the CMD space.

  python3 boot_test.py [--snes9x PATH] [--keep] [--serve]

PATH defaults to ../gtk/build/snes9x-gtk next to this file. snes9x-gtk opens a window, so the test
needs a display. Its config, card and recent-files list go to a temporary folder (XDG_CONFIG_HOME,
XDG_DATA_HOME), which --keep leaves in place. Exits 1 if a check fails.

--serve leaves snes9x running the test ROM afterwards, until Ctrl-C, for other tools such as the
sd2snes repo's utils/usbtest.py: the ROM counts frames in its NMI handler at WRAM $001A (FXPAK
address $F5001A), the address usbtest.py watches by default.
"""

import argparse
import os
import select
import shutil
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time
import urllib.parse
import zlib

OK = 0x00
MENU = "/sd2snes/m3nu.bin"
ROM_PATH = "/roms/FXPAK Boot Test.sfc"
SRM_PATH = "/roms/FXPAK Boot Test.srm"
SRAM_SIZE = 2048


# --- the test ROM ---

def make_rom():
    """A 32 KiB LoROM with 2 KiB battery SRAM. It writes $1234 to WRAM $0012, then counts up the
    16-bit word at WRAM $0010 forever; its NMI handler counts frames in the byte at WRAM $001A."""
    rom = bytearray(32768)
    code = bytes([
        0x78,              # sei
        0x18, 0xFB,        # clc; xce: native mode
        0xC2, 0x30,        # rep #$30: 16-bit A, X, Y
        0x9C, 0x10, 0x00,  # stz $0010
        0xA9, 0x34, 0x12,  # lda #$1234
        0x8D, 0x12, 0x00,  # sta $0012
        0xE2, 0x20,        # sep #$20
        0xA9, 0x80,        # lda #$80
        0x8D, 0x00, 0x42,  # sta $4200: NMI on
        0xC2, 0x20,        # rep #$20
        0xEE, 0x10, 0x00,  # loop: inc $0010
        0x80, 0xFB,        # bra loop
    ])
    nmi = bytes([
        0x48,              # pha
        0x08,              # php
        0xE2, 0x20,        # sep #$20
        0xAD, 0x10, 0x42,  # lda $4210
        0xE6, 0x1A,        # inc $1A
        0x28,              # plp
        0x68,              # pla
        0x40,              # rti
    ])
    rom[0x40:0x40 + len(nmi)] = nmi
    rom[0:len(code)] = code
    h = 0x7FC0
    rom[h:h + 21] = b"FXPAK BOOT TEST".ljust(21)
    rom[h + 0x15] = 0x20  # LoROM
    rom[h + 0x16] = 0x02  # ROM, RAM, battery
    rom[h + 0x17] = 0x05  # 32 KiB of ROM
    rom[h + 0x18] = 0x01  # 2 KiB of SRAM
    rom[h + 0x19] = 0x01  # North America
    rom[h + 0x1A] = 0x33
    struct.pack_into("<HH", rom, h + 0x1C, 0xFFFF, 0x0000)
    struct.pack_into("<H", rom, 0x7FFC, 0x8000)  # emulation-mode reset vector
    struct.pack_into("<H", rom, 0x7FEA, 0x8040)  # native-mode NMI vector
    s = sum(rom) & 0xFFFF
    struct.pack_into("<HH", rom, h + 0x1C, s ^ 0xFFFF, s)
    return bytes(rom)


# --- a client of the FXPAK's USB command protocol over TCP ---

OP_GET, OP_PUT, OP_VGET, OP_VPUT, OP_LS, OP_MKDIR, OP_RM, OP_MV = range(8)
OP_RESET, OP_BOOT, OP_POWER_CYCLE, OP_INFO, OP_MENU_RESET, OP_STREAM, OP_TIME, OP_RESPONSE = range(8, 16)
OP_CRC, OP_STAT = 0x10, 0x11  # $10 is sd2snes+'s CRC
SPACE_FILE, SPACE_SNES, SPACE_MSU, SPACE_CMD = 0, 1, 2, 3
F_EXT = 0x20


class Fxpak:
    def __init__(self, port):
        self.sock = socket.create_connection(("127.0.0.1", port), timeout=15)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def close(self):
        self.sock.close()

    def read(self, n):
        out = b""
        while len(out) < n:
            d = self.sock.recv(n - len(out))
            if not d:
                raise ConnectionError("the device closed the connection")
            out += d
        return out

    def command(self, op, space=SPACE_FILE, flags=0, path=None, size=0, fields=None):
        b = bytearray(512)
        b[0:4] = b"USBA"
        b[4], b[5], b[6] = op, space, flags
        for off, data in (fields or {}).items():
            b[off:off + len(data)] = data
        b[252:256] = struct.pack(">I", size)
        if path is not None:
            p = path.encode("cp1252") + b"\0"
            b[256:256 + len(p)] = p
        self.sock.sendall(bytes(b))
        r = self.read(512)
        assert r[0:4] == b"USBA" and r[4] == OP_RESPONSE, f"not a response: {r[:8]!r}"
        return r

    def send_data(self, data):
        # the legacy PUT takes at least one block, even for 0 bytes
        n = max(1, (len(data) + 511) // 512) * 512
        self.sock.sendall(data + b"\0" * (n - len(data)))

    def info(self):
        """(ext_caps from INFO+EXT, 0 without its marker; the current file from a plain INFO)"""
        r = self.command(OP_INFO, SPACE_SNES)
        recs = ext_records(self.command(OP_INFO, SPACE_SNES, F_EXT)) or {}
        caps = ext_int(recs.get(0x01)) or 0
        return caps, r[16:256].split(b"\0")[0].decode("cp1252")

    def read_mem(self, addr, size, space=SPACE_SNES):
        r = self.command(OP_GET, space, 0, None, size, {256: struct.pack(">I", addr)})
        n = struct.unpack(">I", r[252:256])[0]
        return self.read((n + 511) // 512 * 512)[:n]

    def write_mem(self, addr, data, space=SPACE_SNES):
        r = self.command(OP_PUT, space, 0, None, len(data), {256: struct.pack(">I", addr)})
        self.send_data(data)
        return r[5]

    def put_file(self, path, data):
        r = self.command(OP_PUT, SPACE_FILE, 0, path, len(data))
        self.send_data(data)
        return r[5]

    def get_file(self, path):
        r = self.command(OP_GET, SPACE_FILE, F_EXT, path, 0, {8: struct.pack(">I", 0)})
        n = struct.unpack(">I", r[252:256])[0]
        if r[5]:
            return None
        return self.read((n + 511) // 512 * 512)[:n] if n else b""

    def crc(self, path):
        """The file's CRC-32 with $10 CRC, resuming while the device says partial; None on an error."""
        off, reg = 0, 0
        while True:
            r = self.command(OP_CRC, SPACE_FILE, 0, path, 0, {8: struct.pack(">II", off, reg)})
            if r[5]:
                return None
            if r[6]:
                return struct.unpack(">I", r[24:28])[0] if r[16] == 0 else None
            if not r[7]:
                return None
            off, reg = struct.unpack(">II", r[8:16])


def ext_records(r):
    """The records of an INFO+EXT reply as {tag: payload}, or None without the marker (a plain INFO).
    Areas 24-251 then 388-511; tag 0 ends an area, as does a record that would run past it."""
    if r[16:24] != b"USBA-EXT":
        return None
    recs = {}
    for start, end in ((24, 252), (388, 512)):
        p = start
        while p < end and r[p] != 0:
            if p + 2 > end or p + 2 + r[p + 1] > end:
                break
            recs.setdefault(r[p], r[p + 2:p + 2 + r[p + 1]])
            p += 2 + r[p + 1]
    return recs


def ext_int(p):
    """An integer record's value (big-endian, 1 to 8 bytes), or None if p is missing or unusable."""
    if p is None or not 1 <= len(p) <= 8:
        return None
    return int.from_bytes(p, "big")


failed = False


def check(name, cond):
    global failed
    print(("ok   " if cond else "FAIL ") + name, flush=True)
    if not cond:
        failed = True
    return cond


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def wait_listening(port, proc, seconds=20):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if proc.poll() is not None:
            return False
        try:
            # a connection that closes while waiting is dropped without effect
            socket.create_connection(("127.0.0.1", port), timeout=0.5).close()
            return True
        except OSError:
            time.sleep(0.2)
    return False


def recent_has(data_home, path, seconds=5):
    """Is the file in GTK's recent files (recently-used.xbel)?"""
    xbel = os.path.join(data_home, "recently-used.xbel")
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if os.path.exists(xbel):
            text = open(xbel, encoding="utf-8", errors="replace").read()
            if urllib.parse.unquote(text).find(path) >= 0:
                return True
        time.sleep(0.2)
    return False


def run(snes9x, tmp, serve=False, port=0):
    rom = make_rom()
    port = port or free_port()
    config_home = os.path.join(tmp, "config")
    data_home = os.path.join(tmp, "data")
    os.makedirs(os.path.join(config_home, "snes9x"))
    os.makedirs(data_home)
    # a new config with the drawing that works everywhere: on macOS the default (OpenGL) fails,
    # and snes9x would wait on a modal "Couldn't load display driver" dialog
    with open(os.path.join(config_home, "snes9x", "snes9x.conf"), "w") as f:
        f.write("[Display]\nHardwareAcceleration = none\n")
    env = dict(os.environ, XDG_CONFIG_HOME=config_home, XDG_DATA_HOME=data_home,
               SNES9X_FXPAK_PORT=str(port), SNES9X_FXPAK_SD_MIB="64", SNES9X_FXPAK_HOOK_HOLDOFF_MS="0")
    env.pop("SNES9X_FXPAK_SD_ROOT", None)
    card = os.path.join(config_home, "snes9x", "fxpak-sd")
    log_path = os.path.join(tmp, "snes9x.log")
    log = open(log_path, "wb")
    # no ROM on the command line
    proc = subprocess.Popen([snes9x], env=env, stdout=log, stderr=subprocess.STDOUT)
    try:
        if not check(f"snes9x starts with no ROM, the FXPAK device on port {port}", wait_listening(port, proc)):
            return log_path
        r = Fxpak(port)
        caps, path = r.info()
        check("INFO: the extensions' capabilities ($FFB)", caps & 0xFFB == 0xFFB)
        check(f"INFO: no game, the menu runs ({path!r})", path == MENU)
        check("the virtual SD card folder was created", os.path.isdir(card))

        # upload the ROM and an SRM to the card
        check("make /roms", r.command(OP_MKDIR, SPACE_FILE, 0, "/roms")[5] == OK)
        t = time.monotonic()
        st = r.put_file(ROM_PATH, rom)
        check(f"upload the ROM, {len(rom)} bytes ({time.monotonic() - t:.2f} s)", st == OK)
        check("its CRC-32 on the card matches", r.crc(ROM_PATH) == zlib.crc32(rom))
        check("the ROM is in the card folder", open(os.path.join(card, "roms", "FXPAK Boot Test.sfc"), "rb").read() == rom)
        sram = b"PRELOADED-SRM".ljust(SRAM_SIZE, b"\x00")
        check("upload its .srm", r.put_file(SRM_PATH, sram) == OK)

        # boot it
        st = r.command(OP_BOOT, SPACE_FILE, 0, "/roms/fxpak boot test.SFC")[5]
        check("BOOT, the path in another case", st == OK)
        if st != OK:
            return log_path
        caps, path = r.info()
        check(f"INFO: a game runs, from {path!r}", path == ROM_PATH)
        check("the ROM is mapped at $000000", r.read_mem(0x000000, 32) == rom[:32])
        check("its header is at $007FC0", r.read_mem(0x007FC0, 21) == rom[0x7FC0:0x7FD5])
        check("it ran: WRAM $0012 = $1234", r.read_mem(0xF50012, 2) == b"\x34\x12")
        a = struct.unpack("<H", r.read_mem(0xF50010, 2))[0]
        time.sleep(0.1)
        b = struct.unpack("<H", r.read_mem(0xF50010, 2))[0]
        check(f"it runs: the WRAM counter moves ({a} -> {b})", a != b)
        f0, t0 = r.read_mem(0xF5001A, 1)[0], time.monotonic()
        time.sleep(1)
        f1, t1 = r.read_mem(0xF5001A, 1)[0], time.monotonic()
        fps = ((f1 - f0) & 0xFF) / (t1 - t0)
        check(f"its NMI handler counts frames ({fps:.1f} per second)", 55 < fps < 65)

        # what File > Open ROM Image does besides loading the ROM
        check("its .srm was loaded into SRAM", r.read_mem(0xE00000, 13) == b"PRELOADED-SRM")
        check("it is in the recent files, as from the Open ROM dialog",
              recent_has(data_home, "fxpak-sd/roms/FXPAK Boot Test.sfc"))

        # booting again saves the running game's SRAM first, then loads it again
        check("write SRAM with PUT", r.write_mem(0xE00000, b"SAVED-ON-BOOT") == OK)
        check("BOOT again", r.command(OP_BOOT, SPACE_FILE, 0, ROM_PATH)[5] == OK)
        srm = r.get_file(SRM_PATH)
        check("the running game's SRAM was saved to its .srm first",
              srm is not None and srm[:13] == b"SAVED-ON-BOOT" and len(srm) == SRAM_SIZE)
        check("and loaded again", r.read_mem(0xE00000, 13) == b"SAVED-ON-BOOT")
        check("INFO: still running it", r.info()[1] == ROM_PATH)

        # a failed boot leaves the game running
        check("BOOT of a missing file: error", r.command(OP_BOOT, SPACE_FILE, 0, "/roms/missing.sfc")[5] != OK)
        check("and the game still runs", r.info()[1] == ROM_PATH)

        # the NMI exec hook: code written to $2C00, first byte last, runs once in the next NMI
        code = bytes([
            0x08,                    # php
            0xE2, 0x20,              # sep #$20
            0xA9, 0x5A,              # lda #$5A
            0x8F, 0x20, 0x00, 0x7E,  # sta $7E0020
            0xA9, 0x00,              # lda #$00
            0x8F, 0x00, 0x2C, 0x00,  # sta $002C00: done
            0x28,                    # plp
            0x6C, 0xEA, 0xFF,        # jmp ($FFEA)
        ])
        check("write the routine's tail to CMD $2C01", r.write_mem(0x2C01, code[1:], SPACE_CMD) == OK)
        check("arm it: CMD $2C00", r.write_mem(0x2C00, code[:1], SPACE_CMD) == OK)
        time.sleep(0.2)
        check("the routine ran: WRAM $0020 = $5A, CMD $2C00 = 0",
              r.read_mem(0xF50020, 1) == b"\x5A" and r.read_mem(0x2C00, 1, SPACE_CMD) == b"\x00")
        f0 = r.read_mem(0xF5001A, 1)[0]
        time.sleep(0.1)
        check("and the game's NMI handler still runs", r.read_mem(0xF5001A, 1)[0] != f0)
        r.close()

        if serve:
            print(f"serving the test ROM on 127.0.0.1:{port} (frame counter at $F5001A); Ctrl-C ends", flush=True)
            try:
                while proc.poll() is None:
                    time.sleep(0.5)
            except KeyboardInterrupt:
                pass
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(10)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        log.close()
    return log_path


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--snes9x", default=os.path.join(here, "..", "gtk", "build", "snes9x-gtk"))
    ap.add_argument("--keep", action="store_true", help="keep the temporary folder")
    ap.add_argument("--serve", action="store_true", help="keep snes9x running the test ROM afterwards")
    ap.add_argument("--port", type=int, default=0, help="the device's port (default: a free one)")
    args = ap.parse_args()
    if not os.access(args.snes9x, os.X_OK):
        sys.exit(f"{args.snes9x}: not an executable; build snes9x-gtk or pass --snes9x")
    tmp = tempfile.mkdtemp(prefix="fxpak_boot_test_")
    try:
        log_path = run(os.path.abspath(args.snes9x), tmp, args.serve, args.port)
        if failed:
            print("--- snes9x log ---")
            sys.stdout.write(open(log_path, encoding="utf-8", errors="replace").read())
    finally:
        if args.keep or failed:
            print(f"kept {tmp}")
        else:
            shutil.rmtree(tmp, ignore_errors=True)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
