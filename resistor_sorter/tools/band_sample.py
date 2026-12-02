#!/usr/bin/env python3
"""Record measured band colours for a resistor whose colours you know.

Averages one or more snapshots, measures each band's colour (OpenCV 8-bit Lab, the
same units as palette.h) at the given x-ranges, and appends the samples to a
calibration file. Prints how well the bands stand out from the body and which
recorded colours are too close to tell apart.

Usage:
  python tools/band_sample.py snapshots/a.jpg [b.jpg ...] \
      --bands gold:76-79,black:97-100,red:112-115,grey:122-124,brown:127-130 \
      --rows 86-89,95-98 --body 84-95,102-110,136-142 --note "182R 5%, black bg"
Bands are listed left to right as they appear in the image (x in pixels).
"""
import argparse
import datetime
import json
import os

import cv2
import numpy as np

W = np.array([0.6, 1.0, 1.0])  # de-weight lightness, as in viewer.py
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_OUT = os.path.join(ROOT, "calibration", "bands_black_bg.json")


def rng(s):
    a, b = s.split("-")
    return int(a), int(b)


def dist(u, v):
    return float(np.sqrt((((np.asarray(u) - np.asarray(v)) * W) ** 2).sum()))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("images", nargs="+")
    ap.add_argument("--bands", required=True, help="name:x0-x1,... left to right")
    ap.add_argument("--rows", required=True,
                    help="rows across the body, e.g. 86-89,95-98 (skip the shiny centre line)")
    ap.add_argument("--body", required=True, help="x ranges of plain body colour, e.g. 84-95,102-110")
    ap.add_argument("--note", default="")
    ap.add_argument("--setup", default="close_aec450",
                    help="camera position + exposure tag; the palette is built from one setup only")
    ap.add_argument("--out", default=DEFAULT_OUT)
    a = ap.parse_args()

    img = sum(cv2.imread(p).astype(np.float32) for p in a.images) / len(a.images)
    lab = cv2.cvtColor(img.astype(np.uint8), cv2.COLOR_BGR2LAB).astype(np.float32)
    rows = [y for r in a.rows.split(",") for y in range(rng(r)[0], rng(r)[1] + 1)]
    prof = lab[rows].mean(0)  # Lab per image column
    body = np.median(np.vstack([prof[x0:x1 + 1] for x0, x1 in map(rng, a.body.split(","))]), 0)

    bands = []
    for item in a.bands.split(","):
        name, r = item.split(":")
        x0, x1 = rng(r)
        cols = prof[x0:x1 + 1]
        d = np.sqrt((((cols - body) * W) ** 2).sum(1))
        bands.append(dict(colour=name, x0=x0, x1=x1, lab=[round(float(v), 1) for v in cols[d.argmax()]],
                          contrast=round(float(d.max()), 1)))

    print(f"body Lab {body.round(0).tolist()}")
    for b in bands:
        flag = "  <- weak, close to the body colour" if b["contrast"] < 15 else ""
        print(f"  {b['colour']:7s} x{b['x0']}-{b['x1']}  Lab {b['lab']}  contrast {b['contrast']}{flag}")
    print("closest pairs of different colours (distance < 15 = hard to tell apart):")
    pairs = sorted((dist(p["lab"], q["lab"]), p["colour"], q["colour"])
                   for i, p in enumerate(bands) for q in bands[i + 1:] if p["colour"] != q["colour"])
    for d, p, q in pairs[:3]:
        print(f"  {p}-{q}: {d:.1f}")

    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    data = json.load(open(a.out)) if os.path.exists(a.out) else {"units": "OpenCV 8-bit Lab", "resistors": []}
    data["resistors"].append(dict(time=datetime.datetime.now().isoformat(timespec="seconds"),
                                  setup=a.setup, images=[os.path.relpath(p, ROOT) for p in a.images], note=a.note,
                                  rows=a.rows, body_lab=[round(float(v), 1) for v in body], bands=bands))
    json.dump(data, open(a.out, "w"), indent=1)
    print(f"recorded in {os.path.relpath(a.out, ROOT)} ({len(data['resistors'])} resistors)")


if __name__ == "__main__":
    main()
