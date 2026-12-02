#!/usr/bin/env python3
"""Capture a resistor through the live view and locate its body and bands.

Pauses the live view, takes clean snapshots (f95), averages them, finds the beige body,
finds the bands along it, and saves a zoomed image with an x ruler. Prints the
band_sample.py command to record it once you know the colours (left to right).

Usage: python tools/capture_bands.py NAME [--n 3] [--thr 12]
  NAME: e.g. r4 -> snapshots/close/r4_1.jpg ..., snapshots/close/r4_zoom.png
Needs tools/live_view.py running (http://localhost:8790) with the camera on.
"""
import argparse
import os
import shutil
import time
import urllib.request

import cv2
import numpy as np
from PIL import Image, ImageDraw

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BRIDGE = "http://127.0.0.1:8790"
W = np.array([0.6, 1.0, 1.0])


def get(path):
    return urllib.request.urlopen(BRIDGE + path).read()


def cmd(text):
    urllib.request.urlopen(urllib.request.Request(BRIDGE + "/cmd", data=text.encode()))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("name")
    ap.add_argument("--n", type=int, default=3)
    ap.add_argument("--thr", type=float, default=12, help="band = this far from the body colour")
    a = ap.parse_args()
    out = os.path.join(ROOT, "snapshots", "close")
    os.makedirs(out, exist_ok=True)

    files = []
    get("/live?on=0")
    try:
        time.sleep(0.8)
        for i in range(1, a.n + 1):
            before = os.path.getmtime(os.path.join(ROOT, "snapshots", "latest.jpg"))
            cmd("f95")
            t = time.time()
            while os.path.getmtime(os.path.join(ROOT, "snapshots", "latest.jpg")) == before and time.time() - t < 4:
                time.sleep(0.05)
            f = os.path.join(out, f"{a.name}_{i}.jpg")
            shutil.copy(os.path.join(ROOT, "snapshots", "latest.jpg"), f)
            files.append(f)
    finally:
        get("/live?on=1")

    img = (sum(cv2.imread(f).astype(np.float32) for f in files) / len(files)).astype(np.uint8)
    lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB).astype(np.float32)
    beige = (lab[..., 2] > 145) & (lab[..., 0] > 90)  # warm, fairly bright = body
    rows = np.nonzero(beige.sum(1) >= 25)[0]
    if len(rows) == 0:
        raise SystemExit("No resistor body found (is the camera on and the resistor in view?)")
    cols = np.nonzero(beige[rows.min():rows.max() + 1].sum(0) >= 6)[0]
    y0, y1, x0, x1 = int(rows.min()), int(rows.max()), int(cols.min()), int(cols.max())
    yc = (y0 + y1) // 2
    rws = list(range(y0 + 4, yc - 2)) + list(range(yc + 3, y1 - 3))  # skip the shiny centre line
    prof = lab[rws].mean(0)
    base = np.median(prof[x0:x1 + 1], 0)
    d = np.sqrt((((prof - base) * W) ** 2).sum(1))

    print(f"body x{x0}-{x1} ({x1 - x0 + 1} px) y{y0}-{y1} ({y1 - y0 + 1} px), "
          f"centre ({(x0 + x1) / 2:.0f},{(y0 + y1) / 2:.0f}) vs image centre (160,120)")
    print(f"body Lab {base.round(0).tolist()}   rows {rws[0]}-{yc - 3},{yc + 3}-{rws[-1]}")
    bands, inb = [], False
    for x in range(x0, x1 + 2):
        v = d[x] if x <= x1 else 0
        if v > a.thr and not inb:
            inb, s = True, x
        elif v <= a.thr and inb:
            inb = False
            k = s + int(np.argmax(d[s:x]))
            bands.append((s, x - 1))
            edge = "  (body end?)" if s <= x0 + 2 or x - 1 >= x1 - 2 else ""
            print(f"  band x{s}-{x - 1}: peak Lab {prof[k].round(0).tolist()} contrast {d[k]:.0f}{edge}")

    im = Image.open(files[len(files) // 2]).convert("RGB")
    S, cx0, cy0 = 8, x0 - 8, y0 - 8
    w, h = x1 - x0 + 17, y1 - y0 + 17
    crop = im.crop((cx0, cy0, cx0 + w, cy0 + h)).resize((w * S, h * S), Image.NEAREST)
    dr = ImageDraw.Draw(crop)
    for i in range(0, w, 10):
        dr.line([(i * S, 0), (i * S, 10)], fill=(0, 255, 0))
        dr.text((i * S + 2, 12), str(cx0 + i), fill=(0, 255, 0))
    zoom = os.path.join(out, f"{a.name}_zoom.png")
    crop.save(zoom)
    print(f"zoom: {os.path.relpath(zoom, ROOT)}")
    rel = " ".join(os.path.relpath(f, ROOT) for f in files)
    print(f"record with:\n  python tools/band_sample.py {rel} --bands COLOUR:x0-x1,... "
          f"--rows {rws[0]}-{yc - 3},{yc + 3}-{rws[-1]} --body <plain body x ranges> --note \"...\"")


if __name__ == "__main__":
    main()
