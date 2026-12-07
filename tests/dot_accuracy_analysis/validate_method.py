#!/usr/bin/env python3
"""Check analyze_dots.py against known answers.

Test A (known offsets): paint blue disks (3.5 mm diameter) on the blank scan at
random known offsets from each target, then measure them. The difference between
the painted and the measured error is the method error.

Test B (sheet placement): rotate and shift a real test scan as if it was placed
crooked on the scanner, then measure again. The results must not change.

Usage: uv run validate_method.py blank.pdf sheet1.pdf
"""
import sys
import tempfile
import os

import cv2
import numpy as np

import analyze_dots as A


def run(img, tpl):
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, "t.png")
        cv2.imwrite(p, img)
        rows, info = A.analyse(p, tpl, d)
    return {r["target"]: r for r in rows}, info


def main(blank_path, sheet_path):
    tpl = A.make_template(A.load_image(blank_path), "template_validate.json")
    blank = A.load_image(blank_path)
    frame = A.SheetFrame(A.find_squares(cv2.cvtColor(blank, cv2.COLOR_BGR2GRAY)))
    ppm = frame.px_per_mm
    rng = np.random.default_rng(1)

    # ---- Test A
    diffs = []
    for trial in range(5):
        img = blank.copy()
        truth = {}
        for k, t in tpl["targets_mm"].items():
            off = rng.uniform(-2.0, 2.0, 2)
            truth[k] = off
            c = frame.to_px(np.array(t) + off)
            # Sub-pixel disk: draw at 16x precision with shift=4.
            cv2.circle(img, (int(round(c[0] * 16)), int(round(c[1] * 16))),
                       int(1.75 * ppm * 16), (245, 190, 60), -1, cv2.LINE_AA, shift=4)
        res, _ = run(img, tpl)
        for k, off in truth.items():
            r = res[k]
            diffs.append([r["err_x_mm"] - off[0], r["err_y_mm"] - off[1]])
    diffs = np.array(diffs)
    d = np.hypot(diffs[:, 0], diffs[:, 1])
    print(f"\nTest A, known offsets: n={len(d)}  mean method error {d.mean():.4f} mm, "
          f"max {d.max():.4f} mm")

    # ---- Test B
    sheet = A.load_image(sheet_path)
    ref, _ = run(sheet, tpl)
    h, w = sheet.shape[:2]
    worst = 0.0
    for ang, sh in [(1.5, (30, -20)), (-2.0, (-40, 25)), (0.7, (0, 60))]:
        M = cv2.getRotationMatrix2D((w / 2, h / 2), ang, 1.0)
        M[:, 2] += sh
        moved = cv2.warpAffine(sheet, M, (w, h), flags=cv2.INTER_CUBIC,
                               borderValue=(255, 255, 255))
        res, info = run(moved, tpl)
        dev = max(np.hypot(res[k]["err_x_mm"] - ref[k]["err_x_mm"],
                           res[k]["err_y_mm"] - ref[k]["err_y_mm"])
                  for k in ref if ref[k].get("found"))
        worst = max(worst, dev)
        print(f"Test B, rotate {ang:+.1f} deg shift {sh}: max change in error {dev:.4f} mm")
    print(f"Test B worst change: {worst:.4f} mm")
    os.remove("template_validate.json")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
