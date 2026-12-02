#!/usr/bin/env python3
"""ESP-NOW link test: the vision board sends bins 0-5 to the motor board, one at a
time, and waits for the motor board's DONE reply (movement complete) before the next.

The motor board must run a MotorController that replies STARTED / DONE (see
MotorController/MotorController.ino). With an older motor sketch that doesn't reply,
every bin ends in "Motor FAILED: no reply".

Usage: python tools/link_test.py [PORT|auto] [--bins 0,1,2,3,4,5] [--rounds 1]
Needs the vision board running VisionController (w<k> command). Close the live
view / serial monitor first: only one program can hold the port.
"""
import argparse
import re
import sys
import time

import serial
from serial.tools import list_ports

VISION_MAC = "28:84:85:5A:DE:EC"


def find_port(arg):
    if arg != "auto":
        return arg
    for p in list_ports.comports():
        if (p.serial_number or "").upper() == VISION_MAC:
            return p.device
    sys.exit("Vision board not found (is it plugged in?)")


class Board:
    def __init__(self, port):
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate, self.ser.timeout = port, 115200, 0.05
        self.ser.dtr = self.ser.rts = False
        self.ser.open()
        self.buf = ""

    def lines(self, seconds):
        """Yield text lines from the board for up to `seconds`."""
        end = time.time() + seconds
        while time.time() < end:
            self.buf += self.ser.read(self.ser.in_waiting or 1).decode(errors="replace")
            while "\n" in self.buf:
                line, self.buf = self.buf.split("\n", 1)
                yield line.rstrip("\r")

    def wait_for(self, pattern, seconds):
        for line in self.lines(seconds):
            if re.search(pattern, line):
                return line
        return None

    def send(self, text):
        self.ser.write((text + "\n").encode())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", default="auto")
    ap.add_argument("--bins", default="0,1,2,3,4,5")
    ap.add_argument("--rounds", type=int, default=1)
    ap.add_argument("--timeout", type=float, default=20, help="seconds to wait for DONE per bin")
    a = ap.parse_args()

    b = Board(find_port(a.port))
    # Opening the port may reboot the board: wait for its help text, or 3 s of quiet
    booted = b.wait_for(r"^Commands \(|^\s+w<k>", 8)
    print("board booted" if booted else "board already running")
    b.send("p")
    if not b.wait_for(r"^Params:", 3):
        sys.exit("Board does not answer: is VisionController (with the w command) flashed?")

    results = []
    for r in range(a.rounds):
        for k in map(int, a.bins.split(",")):
            b.send(f"w{k}")
            final = f"no result within {a.timeout:.0f} s"
            for line in b.lines(a.timeout):
                if line.startswith(("Sent:", "Motor STARTED", "Not received", "No reply", "Motor BUSY")):
                    print(f"  {line}")
                if line.startswith(("Motor DONE", "Motor FAILED", "Motor TIMEOUT", "Motor rejected",
                                    "ESP-NOW unavailable", "Use w", "Test queue full")):
                    final = line
                    break
            ok = final.startswith("Motor DONE")
            total = re.search(r"total (\d+) ms", final)
            results.append((k, ok, int(total[1]) if total else None))
            print(f"bin {k}: {'DONE' if ok else 'FAIL'}  {final}")

    done = sum(ok for _, ok, _ in results)
    times = [ms for _, ok, ms in results if ok and ms is not None]
    print(f"\n{done}/{len(results)} moves confirmed DONE"
          + (f", send-to-DONE {min(times)}-{max(times)} ms" if times else ""))


if __name__ == "__main__":
    main()
