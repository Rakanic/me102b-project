#!/usr/bin/env python3
"""Serial console for the VisionController board.

Prints the board's text output, saves snapshot frames ("FRAM" packets from the
"f" command) as JPEG files, and sends commands.

Interactive:      python sorter_console.py PORT
Scripted:         python sorter_console.py PORT --cmd p --cmd f --wait 3
                  (sends each command, prints output for --wait seconds, exits)

Requires: pip install pyserial
"""
import argparse
import os
import struct
import sys
import threading
import time

import serial

MAGIC = b"FRAM"
MAX_FRAME = 2_000_000


class StreamParser:
    """Splits a byte stream into text and FRAM packets ("FRAM" + u32 LE length + JPEG)."""

    def __init__(self):
        self.buf = b""

    def feed(self, data):
        """Returns a list of ("text", bytes) and ("frame", bytes) events."""
        self.buf += data
        events = []
        while True:
            i = self.buf.find(MAGIC)
            if i < 0:
                # Emit complete lines; keep the rest (it may hold the start of MAGIC)
                nl = self.buf.rfind(b"\n")
                if nl >= 0:
                    events.append(("text", self.buf[: nl + 1]))
                    self.buf = self.buf[nl + 1 :]
                return events
            if i > 0:
                events.append(("text", self.buf[:i]))
                self.buf = self.buf[i:]
            if len(self.buf) < 8:
                return events
            (length,) = struct.unpack("<I", self.buf[4:8])
            if length == 0 or length > MAX_FRAME:  # not a real header, skip it
                events.append(("text", self.buf[:4]))
                self.buf = self.buf[4:]
                continue
            if len(self.buf) < 8 + length:
                return events
            payload = self.buf[8 : 8 + length]
            j = payload.find(MAGIC)
            if j >= 0 or payload[:2] != b"\xff\xd8" or payload[-2:] != b"\xff\xd9":
                # Bytes were lost, so this frame ran into the next one: drop it and
                # resync at the next header instead of printing JPEG bytes as text
                events.append(("bad", b""))
                self.buf = self.buf[8 + j :] if j >= 0 else self.buf[4:]
                continue
            events.append(("frame", payload))
            self.buf = self.buf[8 + length :]


def reader(ser, outdir, stop):
    parser = StreamParser()
    count = 0
    while not stop.is_set():
        try:
            data = ser.read(ser.in_waiting or 1)
        except serial.SerialException as e:
            print(f"\n[serial error: {e}]")
            return
        for kind, payload in parser.feed(data):
            if kind == "text":
                sys.stdout.write(payload.decode(errors="replace"))
            elif kind == "bad":
                sys.stdout.write("[damaged snapshot dropped]\n")
            else:
                count += 1
                name = os.path.join(outdir, time.strftime("snap_%Y%m%d_%H%M%S") + f"_{count}.jpg")
                with open(name, "wb") as f:
                    f.write(payload)
                sys.stdout.write(f"[snapshot saved: {name}]\n")
        sys.stdout.flush()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", help="serial port, e.g. /dev/cu.usbmodem1101, /dev/ttyACM0, COM5")
    ap.add_argument("--cmd", action="append", help="command to send (repeatable); exits after --wait")
    ap.add_argument("--wait", type=float, default=3.0, help="seconds to keep reading after the last --cmd")
    ap.add_argument("--out", default="snapshots", help="folder for snapshot JPEGs")
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    ser = serial.Serial()
    ser.port = args.port
    ser.baudrate = 115200
    ser.timeout = 0.1
    ser.dtr = False  # don't toggle the ESP32-S3 into reset/bootloader on open
    ser.rts = False
    ser.open()

    stop = threading.Event()
    t = threading.Thread(target=reader, args=(ser, args.out, stop), daemon=True)
    t.start()
    try:
        if args.cmd:
            for c in args.cmd:
                ser.write((c + "\n").encode())
                time.sleep(0.3)
            time.sleep(args.wait)
        else:
            print("Connected. Type commands (Ctrl+C to quit).")
            for line in sys.stdin:
                ser.write((line.rstrip("\r\n") + "\n").encode())
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        t.join(1)
        ser.close()


if __name__ == "__main__":
    main()
