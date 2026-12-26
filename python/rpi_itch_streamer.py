#!/usr/bin/env python3
"""
Raspberry Pi 4B -> Terasic DE10-Nano (5CSEBA6U23I7) ITCH 5.0 GPIO Streamer

Zero third-party pip packages required!
Automatically compiles and invokes python/rpi_itch_fast.c (native /dev/gpiomem
at ~10-25 MHz) if gcc is installed, with a pure-Python /dev/gpiomem mmap
fallback when --pure-python is requested.

Usage on Raspberry Pi 4B (from repo root):
  1. Check jumper wiring against Event #1:
       python3 python/rpi_itch_streamer.py --pincheck
  2. Verify live FPGA BBO output event-by-event against golden_bbo.csv:
       python3 python/rpi_itch_streamer.py --verify --max-events 5000
  3. Full-speed 200,000-event RAM burst benchmark:
       python3 python/rpi_itch_streamer.py --burst
"""
import argparse
import csv
import mmap
import os
import shutil
import struct
import subprocess
import sys
import time

# BCM2711 /dev/gpiomem word offsets
GPFSEL0_BYTE = 0x00
GPSET0_BYTE  = 0x1C
GPCLR0_BYTE  = 0x28
GPLEV0_BYTE  = 0x34

DATA_SHIFT     = 4
DATA_MASK      = 0xFF << DATA_SHIFT
PIN_WEN        = 1 << 12
PIN_AFULL      = 1 << 13
PIN_BBO_STROBE = 1 << 16
PIN_TRADE_TRIG = 1 << 17
PIN_WCLK       = 1 << 18
PIN_WFULL      = 1 << 19
BBO_BYTE_SHIFT = 20

PIN_SEL0     = 1 << 2
PIN_SEL1     = 1 << 3
PIN_SEL2     = 1 << 14
PIN_SEL3     = 1 << 15
ALL_SEL_MASK = PIN_SEL0 | PIN_SEL1 | PIN_SEL2 | PIN_SEL3

OUT_PINS = (2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 14, 15, 18)
IN_PINS  = (13, 16, 17, 19, 20, 21, 22, 23, 24, 25, 26, 27)
BOOK_TYPES = {ord("A"), ord("F"), ord("E"), ord("C"), ord("X"), ord("D"), ord("U")}


def try_run_native_c(args) -> int:
    here = os.path.dirname(os.path.abspath(__file__))
    c_src = os.path.join(here, "rpi_itch_fast.c")
    c_bin = os.path.join(here, "rpi_itch_fast")

    if not os.path.exists(c_src) or shutil.which("gcc") is None:
        return -1

    need_build = (not os.path.exists(c_bin)) or (os.path.getmtime(c_src) > os.path.getmtime(c_bin))
    if need_build:
        print("[*] Compiling high-speed C /dev/gpiomem driver (gcc -O3)...")
        rc = subprocess.call(["gcc", "-O3", "-Wall", "-o", c_bin, c_src])
        if rc != 0:
            print("[WARN] gcc build failed; falling back to pure-Python /dev/gpiomem.")
            return -1

    cmd = [c_bin, "--itch", args.itch, "--csv", args.csv, "--delay-loops", str(args.delay_loops)]
    if args.pincheck:
        cmd.append("--pincheck")
    elif args.verify or args.live_bbo or args.print_all:
        cmd.append("--verify")
        if args.print_all:
            cmd.append("--print-all")
        elif args.live_bbo:
            cmd.append("--live-bbo")
        if args.pace_ms > 0:
            cmd.extend(["--pace-ms", str(args.pace_ms)])
        if args.max_events > 0:
            cmd.extend(["--max-events", str(args.max_events)])
    elif args.latency:
        cmd.append("--latency")
        if args.max_events > 0:
            cmd.extend(["--max-events", str(args.max_events)])
    else:
        cmd.append("--burst")

    return subprocess.call(cmd)


class PiGpioMem:
    def __init__(self):
        fd = os.open("/dev/gpiomem", os.O_RDWR | os.O_SYNC)
        self.mem = mmap.mmap(fd, 4096, mmap.MAP_SHARED, mmap.PROT_READ | mmap.PROT_WRITE, offset=0)
        os.close(fd)
        self._w32(GPCLR0_BYTE, DATA_MASK | PIN_WEN | PIN_WCLK | ALL_SEL_MASK)

        for bcm in OUT_PINS:
            off = GPFSEL0_BYTE + (bcm // 10) * 4
            shift = (bcm % 10) * 3
            val = self._r32(off)
            self._w32(off, (val & ~(7 << shift)) | (1 << shift))

        for bcm in IN_PINS:
            off = GPFSEL0_BYTE + (bcm // 10) * 4
            shift = (bcm % 10) * 3
            val = self._r32(off)
            self._w32(off, val & ~(7 << shift))

        self._w32(GPCLR0_BYTE, DATA_MASK | PIN_WEN | PIN_WCLK | ALL_SEL_MASK)

    def _r32(self, byte_off: int) -> int:
        return struct.unpack_from("<I", self.mem, byte_off)[0]

    def _w32(self, byte_off: int, val: int) -> None:
        struct.pack_into("<I", self.mem, byte_off, val & 0xFFFFFFFF)

    def almost_full(self) -> bool:
        return bool(self._r32(GPLEV0_BYTE) & PIN_AFULL)

    def clock_byte(self, b: int) -> None:
        set_bits = ((b & 0xFF) << DATA_SHIFT) | PIN_WEN
        clr_bits = (((~b) & 0xFF) << DATA_SHIFT) | PIN_WCLK
        self._w32(GPCLR0_BYTE, clr_bits)
        self._w32(GPSET0_BYTE, set_bits)
        self._w32(GPSET0_BYTE, PIN_WCLK)
        self._w32(GPCLR0_BYTE, PIN_WCLK)

    def release_wclk_reset(self) -> None:
        self._w32(GPCLR0_BYTE, DATA_MASK | PIN_WEN | PIN_WCLK)
        for _ in range(8):
            self._w32(GPSET0_BYTE, PIN_WCLK)
            self._w32(GPCLR0_BYTE, PIN_WCLK)

    def flush_w_pipe(self) -> None:
        self._w32(GPCLR0_BYTE, DATA_MASK | PIN_WEN | PIN_WCLK)
        self._w32(GPSET0_BYTE, PIN_WCLK)
        self._w32(GPCLR0_BYTE, PIN_WCLK)

    def read_bbo(self):
        raw = bytearray(16)
        for idx in range(16):
            sel_bits = (
                (PIN_SEL0 if (idx & 1) else 0)
                | (PIN_SEL1 if (idx & 2) else 0)
                | (PIN_SEL2 if (idx & 4) else 0)
                | (PIN_SEL3 if (idx & 8) else 0)
            )
            self._w32(GPCLR0_BYTE, ALL_SEL_MASK & ~sel_bits)
            self._w32(GPSET0_BYTE, sel_bits)
            raw[idx] = (self._r32(GPLEV0_BYTE) >> BBO_BYTE_SHIFT) & 0xFF
        return struct.unpack("<IIII", raw)


def pure_python_fallback(args) -> int:
    gpio = PiGpioMem()
    bbo = gpio.read_bbo()
    if any(bbo):
        print(f"[!] FPGA holds previous book state {bbo}. Press KEY[0] on DE10-Nano...")
        while any(gpio.read_bbo()):
            time.sleep(0.01)
        time.sleep(0.005)
    gpio.release_wclk_reset()

    with open(args.itch, "rb") as f:
        data = f.read()

    if args.pincheck:
        pos = 0
        sent = 0
        while pos + 2 <= len(data) and sent < 1:
            mlen = (data[pos] << 8) | data[pos + 1]
            mtype = data[pos + 2]
            loc = (data[pos + 3] << 8) | data[pos + 4]
            for b in data[pos : pos + 2 + mlen]:
                gpio.clock_byte(b)
            gpio.flush_w_pipe()
            pos += 2 + mlen
            if loc == 13 and mtype in BOOK_TYPES:
                sent += 1
        time.sleep(0.001)
        got = gpio.read_bbo()
        print(f"GOT BBO: {got} | EXP: (0, 0, 2999000, 16)")
        return 0 if got == (0, 0, 2999000, 16) else 1

    if args.verify:
        with open(args.csv, "r", newline="") as fc:
            rdr = csv.reader(fc)
            next(rdr)
            pos = 0
            verified = 0
            mismatches = 0
            while pos + 2 <= len(data) and (args.max_events <= 0 or verified < args.max_events):
                mlen = (data[pos] << 8) | data[pos + 1]
                mtype = data[pos + 2]
                loc = (data[pos + 3] << 8) | data[pos + 4]
                for b in data[pos : pos + 2 + mlen]:
                    if gpio.almost_full():
                        gpio.flush_w_pipe()
                        while gpio.almost_full():
                            gpio.flush_w_pipe()
                    gpio.clock_byte(b)
                pos += 2 + mlen
                if loc == 13 and mtype in BOOK_TYPES:
                    gpio.flush_w_pipe()
                    got = gpio.read_bbo()
                    row = next(rdr)
                    exp = (int(row[3]), int(row[4]), int(row[5]), int(row[6]))
                    if got != exp:
                        if mismatches < 20:
                            print(f"[MISMATCH seq={row[0]}] got={got} exp={exp}")
                        mismatches += 1
                        if mismatches >= 20:
                            break
                    verified += 1
            print(f"[PYTHON VERIFY] Verified={verified} Mismatches={mismatches}")
            return 0 if mismatches == 0 else 1

    t0 = time.perf_counter()
    for b in data:
        if gpio.almost_full():
            gpio.flush_w_pipe()
            while gpio.almost_full():
                gpio.flush_w_pipe()
        gpio.clock_byte(b)
    gpio.flush_w_pipe()
    dt = time.perf_counter() - t0
    time.sleep(0.002)
    print(f"Streamed {len(data)} bytes in {dt:.3f}s ({len(data)/1e6/dt:.2f} MB/s) | Final BBO: {gpio.read_bbo()}")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Raspberry Pi 4B -> DE10-Nano ITCH 5.0 GPIO Streamer")
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--pincheck", action="store_true", help="Test GPIO wiring on Event #1 (Ask=2999000 x 16)")
    mode.add_argument("--verify", action="store_true", help="Verify all 200,000 FPGA BBO events against golden_bbo.csv")
    mode.add_argument("--live-bbo", action="store_true", help="Stream & print live formatted $ BBO ticker on every Top-of-Book change")
    mode.add_argument("--print-all", action="store_true", help="Stream & print every single verified AAPL event (1..200,000) live")
    mode.add_argument("--latency", action="store_true", help="Measure physical wire-to-wire tick-to-BBO latency (ns)")
    mode.add_argument("--burst", action="store_true", help="Full-speed RAM burst benchmark (default)")
    ap.add_argument("--pace-ms", type=int, default=0, help="Optional delay (ms) between printed rows for human-readable live ticker demo")
    ap.add_argument("--itch", default="data/filtered_stimulus.itch", help="Path to framed binary .itch stimulus")
    ap.add_argument("--csv", default="data/golden_bbo.csv", help="Path to golden_bbo.csv")
    ap.add_argument("--delay-loops", type=int, default=6, help="GPIO setup/hold spin loops in C driver (1=fastest, 6=safe jumper wires)")
    ap.add_argument("--max-events", type=int, default=0, help="Cap verified events in --verify mode (0 = all 200,000)")
    ap.add_argument("--pure-python", action="store_true", help="Force pure-Python /dev/gpiomem driver instead of C")
    args = ap.parse_args()

    if sys.platform != "linux" or not os.path.exists("/dev/gpiomem"):
        print("[!] /dev/gpiomem not found — run this script directly on the Raspberry Pi 4B.")
        return 1

    if not args.pure_python:
        rc = try_run_native_c(args)
        if rc >= 0:
            return rc

    return pure_python_fallback(args)


if __name__ == "__main__":
    sys.exit(main())
