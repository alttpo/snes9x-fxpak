#!/usr/bin/env python3
"""End-to-end test of the Remex device's SD card and $07 boot (sd2snes src/REMEX.md sections 10, 14
and 15), against a real snes9x-gtk:

  1. start snes9x-gtk with no ROM, the Remex device on a free port, and a new config folder, so its
     virtual SD card starts empty;
  2. upload a small generated test ROM, and a .srm for it, to the card with $68/$6B/$69;
  3. boot the ROM with $07;
  4. check that this did what File > Open ROM Image does: the ROM runs, its .srm was loaded, it is in
     the recent files, and booting again saves the running game's SRAM first.

  python3 boot_test.py [--snes9x PATH] [--keep]

PATH defaults to ../gtk/build/snes9x-gtk next to this file. snes9x-gtk opens a window, so the test
needs a display. Its config, card and recent-files list go to a temporary folder (XDG_CONFIG_HOME,
XDG_DATA_HOME), which --keep leaves in place. Exits 1 if a check fails.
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

OK, BAD_PATH, IO_ERROR = 0x00, 0x0E, 0x0D
F_FS, F_INFO, F_BOOT = 1 << 0, 1 << 1, 1 << 4
MAX_IO = 4096
ROM_PATH = "/roms/Remex Boot Test.sfc"
SRM_PATH = "/roms/Remex Boot Test.srm"
SRAM_SIZE = 2048


# --- the test ROM ---

def make_rom():
    """A 32 KiB LoROM with 2 KiB battery SRAM. It writes $1234 to WRAM $0012 and then counts up
    the 16-bit word at WRAM $0010 forever."""
    rom = bytearray(32768)
    code = bytes([
        0x78,              # sei
        0x18, 0xFB,        # clc; xce: native mode
        0xC2, 0x30,        # rep #$30: 16-bit A, X, Y
        0x9C, 0x10, 0x00,  # stz $0010
        0xA9, 0x34, 0x12,  # lda #$1234
        0x8D, 0x12, 0x00,  # sta $0012
        0xEE, 0x10, 0x00,  # loop: inc $0010
        0x80, 0xFB,        # bra loop
    ])
    rom[0:len(code)] = code
    h = 0x7FC0
    rom[h:h + 21] = b"REMEX BOOT TEST".ljust(21)
    rom[h + 0x15] = 0x20  # LoROM
    rom[h + 0x16] = 0x02  # ROM, RAM, battery
    rom[h + 0x17] = 0x05  # 32 KiB of ROM
    rom[h + 0x18] = 0x01  # 2 KiB of SRAM
    rom[h + 0x19] = 0x01  # North America
    rom[h + 0x1A] = 0x33
    struct.pack_into("<HH", rom, h + 0x1C, 0xFFFF, 0x0000)
    struct.pack_into("<H", rom, 0x7FFC, 0x8000)  # emulation-mode reset vector
    s = sum(rom) & 0xFFFF
    struct.pack_into("<HH", rom, h + 0x1C, s ^ 0xFFFF, s)
    return bytes(rom)


# --- a Remex client over TCP (see sd2snes utils/remextest.py for the full one) ---

class Remex:
    def __init__(self, port):
        self.addr = ("127.0.0.1", port)
        self.sock = None
        self.buf = b""
        self.seq = 0

    def enter(self):
        """Connect (a reset, as on the serial port) and enter Remex: hello's payload."""
        if self.sock:
            self.sock.close()
        self.sock = socket.create_connection(self.addr, timeout=5)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.buf = b""
        nonce = os.urandom(4)
        block = bytearray(512)
        block[0:4] = b"USBA"
        block[4] = 0x10
        block[7] = 1
        block[8:12] = nonce
        self.sock.sendall(block)
        end = time.monotonic() + 5
        while True:
            i = self.buf.find(nonce)
            if i >= 5 and self.buf[i - 5:i - 2] == b"\x01\xFF\x00":
                break
            self._fill(end)
        self.buf = self.buf[i - 5:]
        self.seq = 0
        return self.frame()[3]

    def _fill(self, end):
        wait = end - time.monotonic()
        if wait <= 0:
            raise TimeoutError("no answer from the device")
        r, _, _ = select.select([self.sock], [], [], wait)
        if r:
            d = self.sock.recv(65536)
            if not d:
                raise ConnectionError("the device closed the connection")
            self.buf += d

    def _read(self, n, end):
        while len(self.buf) < n:
            self._fill(end)
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def frame(self, timeout=5.0):
        end = time.monotonic() + timeout
        op, seq, status, length = struct.unpack("<BBBH", self._read(5, end))
        return op, seq, status, self._read(length, end)

    def send(self, op, payload=b""):
        seq = self.seq
        self.seq = (self.seq + 1) & 0xFF
        self.sock.sendall(struct.pack("<BBH", op, seq, len(payload)) + payload)
        return seq

    def recv(self, op, seq, timeout=5.0):
        while True:
            rop, rseq, st, data = self.frame(timeout)
            if rop & 0x80:
                continue  # watcher events
            assert (rop, rseq) == (op & 0x7F, seq), f"response {rop:02x}/{rseq}, want {op:02x}/{seq}"
            return st, data

    def call(self, op, payload=b"", timeout=5.0):
        return self.recv(op, self.send(op, payload), timeout)

    # helpers

    def info(self):
        st, d = self.call(0x04, timeout=10)
        assert st == OK, f"$04: status {st:02x}"
        state = d[8]
        i = 10
        i += 1 + d[i]  # version
        i += 1 + d[i]  # device name
        n = struct.unpack_from("<H", d, i)[0]
        return state, d[i + 2:i + 2 + n].decode("utf-8")

    def read_mem(self, addr, size):
        st, d = self.call(0x21, struct.pack("<I", addr | (size << 24)))
        assert st == OK, f"$21 ${addr:06x}: status {st:02x}"
        return d

    def write_mem(self, addr, data):
        st, _ = self.call(0x31, struct.pack("<I", addr | (len(data) << 24)) + data)
        return st

    def put_file(self, path, data):
        """Create or replace a file: the statuses of open, the writes, and close."""
        seqs = [(0x68, self.send(0x68, bytes([0, 0x0A]) + pth(path)))]
        for off in range(0, len(data), MAX_IO):
            seqs.append((0x6B, self.send(0x6B, bytes([0, 0]) + struct.pack("<I", off) + data[off:off + MAX_IO])))
        seqs.append((0x69, self.send(0x69, b"\x00")))
        return [self.recv(op, q)[0] for op, q in seqs]

    def get_file(self, path):
        st, d = self.call(0x68, bytes([0, 0x01]) + pth(path))
        if st != OK:
            return None
        size = struct.unpack("<I", d)[0]
        out = b""
        while len(out) < size:
            st, d = self.call(0x6A, b"\x00" + struct.pack("<IH", len(out), min(MAX_IO, size - len(out))))
            assert st == OK and d
            out += d
        self.call(0x69, b"\x00")
        return out

    def crc(self, path, size):
        self.call(0x68, bytes([0, 0x01]) + pth(path))
        st, d = self.call(0x6D, b"\x00" + struct.pack("<III", 0, size, 0))
        self.call(0x69, b"\x00")
        return struct.unpack("<I", d)[0] if st == OK else None


def pth(p):
    b = p.encode()
    return struct.pack("<H", len(b)) + b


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


def run(snes9x, tmp):
    rom = make_rom()
    port = free_port()
    config_home = os.path.join(tmp, "config")
    data_home = os.path.join(tmp, "data")
    os.makedirs(os.path.join(config_home, "snes9x"))
    os.makedirs(data_home)
    # a new config with the drawing that works everywhere: on macOS the default (OpenGL) fails,
    # and snes9x would wait on a modal "Couldn't load display driver" dialog
    with open(os.path.join(config_home, "snes9x", "snes9x.conf"), "w") as f:
        f.write("[Display]\nHardwareAcceleration = none\n")
    env = dict(os.environ, XDG_CONFIG_HOME=config_home, XDG_DATA_HOME=data_home,
               SNES9X_REMEX_PORT=str(port), SNES9X_REMEX_SD_MIB="64", SNES9X_REMEX_HOOK_HOLDOFF_MS="0")
    env.pop("SNES9X_REMEX_SD_ROOT", None)
    card = os.path.join(config_home, "snes9x", "remex-sd")
    log_path = os.path.join(tmp, "snes9x.log")
    log = open(log_path, "wb")
    # no ROM on the command line
    proc = subprocess.Popen([snes9x], env=env, stdout=log, stderr=subprocess.STDOUT)
    try:
        if not check(f"snes9x starts with no ROM, Remex on port {port}", wait_listening(port, proc)):
            return log_path
        r = Remex(port)
        hello = r.enter()
        features = struct.unpack_from("<I", hello, 16)[0] if len(hello) >= 20 else 0
        check("hello: filesystem, $04 and $07 offered",
              features & (F_FS | F_INFO | F_BOOT) == F_FS | F_INFO | F_BOOT)
        check("the virtual SD card folder was created", os.path.isdir(card))
        state, path = r.info()
        check("$04: no ROM loaded", state & 1 == 0 and path == "")

        # upload the ROM and an SRM to the card
        st, _ = r.call(0x63, b"\x03" + pth("/roms"))
        check("make /roms", st == OK)
        t = time.monotonic()
        sts = r.put_file(ROM_PATH, rom)
        check(f"upload the ROM, {len(rom)} bytes ({time.monotonic() - t:.2f} s)", all(s == OK for s in sts))
        check("its CRC-32 on the card matches", r.crc(ROM_PATH, len(rom)) == zlib.crc32(rom))
        check("the ROM is in the card folder", open(os.path.join(card, "roms", "Remex Boot Test.sfc"), "rb").read() == rom)
        sram = b"PRELOADED-SRM".ljust(SRAM_SIZE, b"\x00")
        check("upload its .srm", all(s == OK for s in r.put_file(SRM_PATH, sram)))

        # boot it
        st, d = r.call(0x07, b"\x00" + pth("/roms/remex boot test.SFC"), timeout=15)
        check("$07 boot, the path in another case", st == OK)
        if st != OK:
            print(f"  status {st:02x} {d.hex()}")
            return log_path
        state, path = r.info()
        check(f"$04: a game runs, from {path!r}", state & 1 and path == ROM_PATH)
        check("the ROM is mapped at $000000", r.read_mem(0x000000, 32) == rom[:32])
        check("its header is at $007FC0", r.read_mem(0x007FC0, 21) == rom[0x7FC0:0x7FD5])
        check("it ran: WRAM $0012 = $1234", r.read_mem(0xF50012, 2) == b"\x34\x12")
        a = struct.unpack("<H", r.read_mem(0xF50010, 2))[0]
        time.sleep(0.1)
        b = struct.unpack("<H", r.read_mem(0xF50010, 2))[0]
        check(f"it runs: the WRAM counter moves ({a} -> {b})", a != b)

        # what File > Open ROM Image does besides loading the ROM
        check("its .srm was loaded into SRAM", r.read_mem(0xE00000, 13) == b"PRELOADED-SRM")
        check("it is in the recent files, as from the Open ROM dialog",
              recent_has(data_home, "remex-sd/roms/Remex Boot Test.sfc"))

        # booting again saves the running game's SRAM first, then loads it again
        check("write SRAM through Remex", r.write_mem(0xE00000, b"SAVED-ON-BOOT") == OK)
        st, _ = r.call(0x07, b"\x00" + pth(ROM_PATH), timeout=15)
        check("$07 boot again", st == OK)
        srm = r.get_file(SRM_PATH)
        check("the running game's SRAM was saved to its .srm first",
              srm is not None and srm[:13] == b"SAVED-ON-BOOT" and len(srm) == SRAM_SIZE)
        check("and loaded again", r.read_mem(0xE00000, 13) == b"SAVED-ON-BOOT")
        state, path = r.info()
        check("$04: still running it", state & 1 and path == ROM_PATH)

        # a failed boot leaves the game running
        st, d = r.call(0x07, b"\x00" + pth("/roms/missing.sfc"), timeout=15)
        check("$07 of a missing file: IO_ERROR FR_NO_FILE", st == IO_ERROR and d[:1] == b"\x04")
        state, path = r.info()
        check("and the game still runs", state & 1 and path == ROM_PATH)
        r.sock.close()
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
    args = ap.parse_args()
    if not os.access(args.snes9x, os.X_OK):
        sys.exit(f"{args.snes9x}: not an executable; build snes9x-gtk or pass --snes9x")
    tmp = tempfile.mkdtemp(prefix="remex_boot_test_")
    try:
        log_path = run(os.path.abspath(args.snes9x), tmp)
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
