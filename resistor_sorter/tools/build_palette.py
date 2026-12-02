#!/usr/bin/env python3
"""Build the band-colour palette from recorded resistors (calibration/bands_black_bg.json).

Uses only entries from one camera setup (--setup). For each colour: the mean Lab of
its samples. Band lightness is scaled relative to the body's (to a body lightness of
165), which cancels small brightness differences between resistors and positions.

Checks:
  - leave-one-out: each band is classified with a palette built WITHOUT that band;
    only meaningful for colours seen on more than one band
  - closest pairs of palette colours (distance < 15 = easy to confuse)

Writes calibration/palette_<setup>.json and calibration/palette_<setup>.h (same
format as esp32s3_usb_cam_stream/palette.h: OpenCV 8-bit Lab).

Usage: python tools/build_palette.py [--setup close_aec450]
"""
import argparse
import datetime
import json
import os

import numpy as np

W = np.array([0.6, 1.0, 1.0])  # de-weight lightness, as in viewer.py
BODY_L = 165.0
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CAL = os.path.join(ROOT, "calibration", "bands_black_bg.json")
ORDER = ["black", "brown", "red", "orange", "yellow", "green", "blue", "violet", "grey", "white", "gold", "silver"]


DIGIT = {c: i for i, c in enumerate(ORDER[:10])}
MULT = {**{c: 10.0 ** i for i, c in enumerate(ORDER[:10])}, "gold": 0.1, "silver": 0.01}
TOL = {"brown": "1%", "red": "2%", "green": "0.5%", "blue": "0.25%", "violet": "0.1%",
       "grey": "0.05%", "gold": "5%", "silver": "10%"}


def decode(colours):
    """Colours left to right -> (ohms, tolerance) or None. The tolerance band
    (gold/silver, or the band at the end) decides the reading direction."""
    seq = list(colours)
    if seq[0] in ("gold", "silver") and seq[-1] not in ("gold", "silver"):
        seq = seq[::-1]  # tolerance is on the left: read from the right
    digits, mult, tol = seq[:-2], seq[-2], seq[-1]
    if len(seq) < 4 or any(c not in DIGIT for c in digits) or mult not in MULT or tol not in TOL:
        return None
    value = 0
    for c in digits:
        value = value * 10 + DIGIT[c]
    return value * MULT[mult], TOL[tol]


def fmt(ohms):
    for unit, f in (("M", 1e6), ("k", 1e3)):
        if ohms >= f:
            return f"{ohms / f:g}{unit}"
    return f"{ohms:g}"


def dist(u, v):
    return float(np.sqrt((((np.asarray(u) - np.asarray(v)) * W) ** 2).sum()))


def rel(band, res):
    lab = band["lab"]
    return [lab[0] * BODY_L / res["body_lab"][0], lab[1], lab[2]]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--setup", default="close_aec450")
    a = ap.parse_args()

    res = [r for r in json.load(open(CAL))["resistors"] if r.get("setup") == a.setup]
    samples = [(b["colour"], rel(b, r), r.get("note", "").split(":")[0] or f"entry {i + 1}") for i, r in enumerate(res) for b in r["bands"] if not b.get("outlier")]
    print(f"setup {a.setup}: {len(res)} resistors, {len(samples)} bands")

    pal = {c: np.mean([s for n, s, _ in samples if n == c], 0) for c in ORDER if any(n == c for n, _, _ in samples)}
    counts = {c: sum(n == c for n, _, _ in samples) for c in pal}
    missing = [c for c in ORDER if c not in pal]
    print("colours:", ", ".join(f"{c} ({counts[c]})" for c in pal), "| still missing:", ", ".join(missing) or "none")

    print("\nleave-one-out (colours with 2+ samples):")
    tested = ok = 0
    for k, (name, lab, ri) in enumerate(samples):
        if counts[name] < 2:
            continue
        others = [(n, s) for j, (n, s, _) in enumerate(samples) if j != k]
        p = {c: np.mean([s for n, s in others if n == c], 0) for c in pal}
        ds = sorted((dist(lab, v), c) for c, v in p.items())
        tested += 1
        ok += ds[0][1] == name
        print(f"  {ri:10s} {name:6s} -> {ds[0][1]:6s} ({ds[0][0]:4.1f})  next {ds[1][1]} ({ds[1][0]:.1f})"
              f"  {'OK' if ds[0][1] == name else 'WRONG'}")
    print(f"  {ok}/{tested} correct" if tested else "  nothing to test yet")

    print("\nvalues (each band classified with that band left out of the palette where possible):")
    good = 0
    for i, r in enumerate(res):
        name = r.get("note", "").split(":")[0] or f"entry {i + 1}"
        truth = [b["colour"] for b in r["bands"]]
        read = []
        for b in r["bands"]:
            lab = rel(b, r)
            others = [(n, x) for n, x, who in samples if not (who == name and n == b["colour"] and np.allclose(x, lab))]
            p = {c: np.mean([x for n, x in others if n == c], 0) for c in pal if any(n == c for n, _ in others)}
            if b["colour"] not in p:  # only sample of this colour: can't leave it out
                p[b["colour"]] = pal[b["colour"]]
            read.append(min(p, key=lambda c: dist(lab, p[c])))
        want, got = decode(truth), decode(read)
        ok = got == want
        good += ok
        show = lambda v: f"{fmt(v[0])} ohm {v[1]}" if v else "can't decode"
        print(f"  {name:10s} read {'-'.join(read):32s} -> {show(got):18s} expected {show(want):18s} {'OK' if ok else 'WRONG'}")
    print(f"  {good}/{len(res)} values correct")

    print("\nclosest palette pairs:")
    pairs = sorted((dist(pal[p], pal[q]), p, q) for i, p in enumerate(pal) for q in list(pal)[i + 1:])
    for d, p, q in pairs[:4]:
        print(f"  {p}-{q}: {d:.1f}{'  <- easy to confuse' if d < 15 else ''}")

    out = os.path.join(ROOT, "calibration", f"palette_{a.setup}")
    json.dump({"setup": a.setup, "body_l": BODY_L, "units": "OpenCV 8-bit Lab, L relative to body",
               "colours": {c: [round(float(x), 1) for x in v] for c, v in pal.items()}, "samples": counts},
              open(out + ".json", "w"), indent=1)
    with open(out + ".h", "w") as f:
        f.write(f"// Generated by tools/build_palette.py on {datetime.date.today()} from setup {a.setup}.\n")
        f.write(f"// Band colours on the black background, OpenCV 8-bit Lab (L*255/100, a+128, b+128).\n")
        f.write(f"// L is scaled so the body's lightness is {BODY_L:.0f}: scale a measured band's L by {BODY_L:.0f}/bodyL first.\n")
        f.write(f"// Missing colours (not calibrated yet): {', '.join(missing) or 'none'}\n#pragma once\n#include <stdint.h>\n\n")
        f.write(f"#define N_PALETTE {len(pal)}\nstatic const char *const PALETTE_NAMES[N_PALETTE] = {{"
                + ", ".join(f'"{c}"' for c in pal) + "};\n")
        f.write("static const uint8_t PALETTE_LAB[N_PALETTE][3] = {\n")
        for c, v in pal.items():
            f.write(f"  {{{int(round(v[0])):3d}, {int(round(v[1])):3d}, {int(round(v[2])):3d}}},  // {c} ({counts[c]} samples)\n")
        f.write("};\n")
    sketch = os.path.join(ROOT, "VisionController", "palette.h")  # what the board compiles
    with open(out + ".h") as src, open(sketch, "w") as dst:
        dst.write(src.read())
    print(f"\nwrote {os.path.relpath(out, ROOT)}.json and .h, and {os.path.relpath(sketch, ROOT)}")


if __name__ == "__main__":
    main()
