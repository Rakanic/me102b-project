#!/usr/bin/env python3
"""Test the on-board reader (VisionController/ResistorVision.h) on the PC.

Compiles tools/vision_test.cpp with the same header the board uses, converts every
single calibration frame (not the averages) to raw RGB565 like the camera delivers,
and checks the value read against the colours recorded in bands_black_bg.json.
Also runs frames with no resistor to check nothing is read there.

--move also checks each frame with the resistor shifted to other heights (rolling the
image, as if the belt carried it) and with vertical motion blur of --blur px.

Usage: python tools/test_vision.py [--setup close_aec450] [-v] [--move] [--blur 4]
"""
import argparse
import glob
import json
import os
import re
import subprocess
import tempfile

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SORT_VALUES = {int(v) for v in re.findall(r"\{(\d+),\s*-?\d+\}", open(os.path.join(ROOT, "VisionController", "SortValues.h")).read())}
DIGIT = ["black", "brown", "red", "orange", "yellow", "green", "blue", "violet", "grey", "white"]


def expected(colours):
    c = list(colours)
    if c[0] == "gold":
        c = c[::-1]
    return (DIGIT.index(c[0]) * 10 + DIGIT.index(c[1])) * 10 ** DIGIT.index(c[2])


ROTATE = 0


def to_rgb565(jpg, out, shift=0, blur=0):
    bgr = cv2.imread(jpg)
    if ROTATE:  # tilt the resistor (about the frame centre; edges filled by reflection)
        M = cv2.getRotationMatrix2D((160, 120), ROTATE, 1.0)
        bgr = cv2.warpAffine(bgr, M, (320, 240), borderMode=cv2.BORDER_REFLECT)
    if shift:
        bgr = np.roll(bgr, shift, axis=0)
    if blur > 1:  # belt motion during the exposure smears vertically
        bgr = cv2.blur(bgr, (1, blur))
    r, g, b = (bgr[..., 2].astype(np.uint16), bgr[..., 1].astype(np.uint16), bgr[..., 0].astype(np.uint16))
    p = ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)
    p.astype(">u2").tofile(out)  # high byte first, as the camera sends it


def fmt(v):
    return f"{v / 1000:g}k" if v >= 1000 else f"{v}"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--setup", default="close_aec450")
    ap.add_argument("-v", action="store_true", help="print every band")
    ap.add_argument("--move", action="store_true", help="also test shifted copies (y 20..220)")
    ap.add_argument("--blur", type=int, default=0, help="vertical motion blur in px")
    ap.add_argument("--rotate", type=float, default=0, help="tilt every frame by this many degrees")
    a = ap.parse_args()
    global ROTATE
    ROTATE = a.rotate

    tmp = tempfile.mkdtemp()
    exe = os.path.join(tmp, "vision_test")
    subprocess.run(["clang++", "-std=c++17", "-O2", "-Wall", "-I", os.path.join(ROOT, "VisionController"),
                    os.path.join(ROOT, "tools", "vision_test.cpp"), "-o", exe], check=True)

    cases = []  # (jpg, expected ohms or None for empty, label)
    for r in json.load(open(os.path.join(ROOT, "calibration", "bands_black_bg.json")))["resistors"]:
        if r.get("setup") != a.setup:
            continue
        exp = expected([b["colour"] for b in r["bands"]])
        faded = any(b.get("outlier") for b in r["bands"])
        for img in r["images"]:
            cases.append((os.path.join(ROOT, img), exp, r["note"].split(":")[0], faded, 0))
    for img in sorted(glob.glob(os.path.join(ROOT, "snapshots", "close", "frame_*.jpg"))):
        cases.append((img, None, "no resistor?", False, 0))
    if a.move:  # same frames, resistor centre moved to y = 20, 40, ... 220
        base = [c for c in cases if c[1] is not None]
        for jpg, exp, label, faded, _ in base:
            yc = {"resistor 2": 73, "resistor 3": 81, "resistor 4": 102}.get(label)
            yc = yc or (74 if int(label.split()[1]) <= 8 else 135)
            for target in range(20, 221, 20):
                cases.append((jpg, exp, label, faded, target - yc))

    raws = []
    for i, (jpg, *_, shift) in enumerate(cases):
        raw = os.path.join(tmp, f"{i}.raw")
        to_rgb565(jpg, raw, shift, a.blur)
        raws.append(raw)
    lines = subprocess.run([exe] + raws, check=True, capture_output=True, text=True).stdout.splitlines()

    ok = wrong = unread = edge = 0
    for (jpg, exp, label, faded, shift), line in zip(cases, lines):
        r = json.loads(line)
        got = r["ohms"]
        bands = " ".join(f"{'*' if i in r['used'] and r['why'] != 'fewer than 4 bands' else ''}{b['colour']}({b['dist']:.0f}/{b['contrast']:.0f})"
                         for i, b in enumerate(r["bands"]))
        if exp is not None and exp not in SORT_VALUES:
            verdict = "OK (not a sort value: unknown)" if not got else "WRONG (not a sort value)"
            if got:
                wrong += 1
            else:
                ok += 1
        elif exp is None:
            verdict = "OK (nothing read)" if not got else "WRONG (read something)"
        elif got == exp:
            verdict, ok = "OK", ok + 1
        elif got == 0 and not r["complete"] and r["found"]:
            verdict, edge = "at the image edge (no reading, expected)", edge + 1
        elif got == 0:
            verdict, unread = ("unreadable (faded part: expected)" if faded else "UNREADABLE"), unread + 1
        else:
            verdict, wrong = "WRONG", wrong + 1
        if shift and not a.v and got == exp:
            continue  # moved copies: only show problems
        print(f"{label:12s} {os.path.basename(jpg):18s} y{r['yc']:5.0f} tilt {r['slope']:+.2f} "
              f"cost {r['cost']:4.0f} margin {r['margin']:4.0f} -> {fmt(got) if got else '-':5s} want {fmt(exp) if exp else '-':5s} {verdict}"
              f"{'  [' + r['why'] + ']' if r['why'] else ''}")
        if a.v or (exp and got != exp):
            print(f"      body x{r['x0']}-{r['x1']} y{r['yTop']}-{r['yBot']} Lab {r['body']}  bands: {bands}")
    n = sum(1 for c in cases if c[1] is not None)
    print(f"\n{ok}/{n} frames read correctly, {wrong} wrong, {unread} unreadable"
          + (f", {edge} cut off at the image edge" if edge else ""))


if __name__ == "__main__":
    main()
