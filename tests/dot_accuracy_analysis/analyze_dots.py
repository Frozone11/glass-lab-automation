#!/usr/bin/env python3
"""Measure pen-dot position error on the 'Accuracy test sheet - ArUco grasping'.

Method
------
1. Find the four black scale squares. Two squares are 100 mm apart horizontally
   (HL, HR) and two are 100 mm apart vertically (VT, VB).
2. Build a sheet frame in mm: origin at HL, x along HL->HR, y along VT->VB.
   x and y are scaled separately, so scanner scale errors in each axis cancel.
   The printed sheet is aligned with the gripper, so sheet +x = gripper +x and
   sheet +y = gripper +y.
3. Target circle centres come from a template made from an unmarked (blank)
   scan of the same sheet (--make-template). The template stores the circle
   centres in the sheet frame.
4. The blue dots are found by colour (HSV). Each dot is matched to the nearest
   target. The dot centre is the area centroid of the blue blob.
5. As an independent check, the printed ring of each target is also fitted on
   the marked sheet (fixed radius, visible arc only). The distance between the
   fitted ring and the template position is reported as 'ring_check_mm'.

Usage
-----
    uv add opencv-python numpy
    uv run analyze_dots.py --make-template blank.pdf          # once
    uv run analyze_dots.py sheet1.pdf sheet2.pdf --csv results.csv

PDF input needs `pdftoppm` (poppler). PNG/JPG/TIFF input works directly.
An overlay PNG is written next to each input for visual checking.
"""
import argparse
import csv
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile

import cv2
import numpy as np

SCALE_MM = 100.0          # distance between square centres
RING_RADIUS_MM = 1.0      # printed circle radius = pass zone (+-1 mm)
MATCH_RADIUS_MM = 4.0     # max distance dot <-> target for a match
RENDER_DPI = 600


# ---------------------------------------------------------------- input
def load_image(path):
    if path.lower().endswith(".pdf"):
        if not shutil.which("pdftoppm"):
            sys.exit("pdftoppm not found. Install poppler or give a PNG.")
        with tempfile.TemporaryDirectory() as d:
            out = os.path.join(d, "page")
            subprocess.run(["pdftoppm", "-r", str(RENDER_DPI), "-png",
                            "-singlefile", path, out], check=True)
            img = cv2.imread(out + ".png")
    else:
        img = cv2.imread(path)
    if img is None:
        sys.exit(f"Cannot read {path}")
    return img


# ---------------------------------------------------------------- squares
def find_squares(gray):
    """Return dict HL, HR, VT, VB with sub-pixel centres of the scale squares."""
    _, bw = cv2.threshold(gray, 100, 255, cv2.THRESH_BINARY_INV)
    n, _, st, cen = cv2.connectedComponentsWithStats(bw)
    cand = []
    for i in range(1, n):
        x, y, w, h, a = st[i]
        if a > 50 and 0.8 < w / h < 1.25 and a / (w * h) > 0.85:
            cand.append((a, cen[i]))
    if len(cand) < 4:
        sys.exit("Found fewer than 4 scale squares.")
    # Keep the 4 blobs with the most similar area (the squares).
    areas = np.array([c[0] for c in cand], float)
    med = np.median(sorted(areas)[-6:])
    cand = sorted(cand, key=lambda c: abs(c[0] - med))[:4]
    pts = np.array([c[1] for c in cand])
    # Pair the squares: the horizontal pair shares y, the vertical pair shares x.
    best = None
    for i in range(4):
        for j in range(i + 1, 4):
            rest = [k for k in range(4) if k not in (i, j)]
            a, b = pts[i], pts[j]
            c, d = pts[rest[0]], pts[rest[1]]
            score = abs(a[1] - b[1]) + abs(c[0] - d[0])  # (i,j) horizontal
            if best is None or score < best[0]:
                best = (score, (i, j), rest)
    (i, j), rest = best[1], best[2]
    hl, hr = sorted([pts[i], pts[j]], key=lambda p: p[0])
    vt, vb = sorted([pts[rest[0]], pts[rest[1]]], key=lambda p: p[1])
    return {"HL": hl, "HR": hr, "VT": vt, "VB": vb}


class SheetFrame:
    """Affine map image px <-> sheet mm built from the scale squares."""

    def __init__(self, sq):
        self.o = sq["HL"]
        self.u = (sq["HR"] - sq["HL"]) / SCALE_MM   # px per mm along x
        self.v = (sq["VB"] - sq["VT"]) / SCALE_MM   # px per mm along y
        self.M = np.column_stack([self.u, self.v])
        self.Minv = np.linalg.inv(self.M)
        self.px_per_mm = (np.linalg.norm(self.u) + np.linalg.norm(self.v)) / 2
        cosang = np.dot(self.u, self.v) / (np.linalg.norm(self.u) * np.linalg.norm(self.v))
        self.skew_deg = math.degrees(math.acos(np.clip(cosang, -1, 1))) - 90.0
        self.rot_deg = math.degrees(math.atan2(self.u[1], self.u[0]))

    def to_mm(self, p):
        return self.Minv @ (np.asarray(p, float) - self.o)

    def to_px(self, q):
        return self.o + self.M @ np.asarray(q, float)


# ---------------------------------------------------------------- template
def make_template(img, out_path):
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    frame = SheetFrame(find_squares(gray))
    ppm = frame.px_per_mm
    _, bw = cv2.threshold(gray, 140, 255, cv2.THRESH_BINARY_INV)
    contours, hier = cv2.findContours(bw, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    rings = []
    for k, c in enumerate(contours):
        if hier[0][k][3] != -1:          # outer contours only
            continue
        x, y, w, h = cv2.boundingRect(c)
        d_mm = (w + h) / 2 / ppm
        if not (1.8 < d_mm < 2.6 and 0.93 < w / h < 1.07):
            continue
        child = hier[0][k][2]
        if child == -1:                 # must be hollow
            continue
        hole = cv2.contourArea(contours[child])
        if hole < 0.3 * w * h:
            continue
        (cx, cy), r = cv2.minEnclosingCircle(c)
        # Better centre: ellipse fit on outer + inner contour mean.
        e1 = cv2.fitEllipse(c)[0]
        e2 = cv2.fitEllipse(contours[child])[0] if len(contours[child]) >= 5 else e1
        centre = ((e1[0] + e2[0]) / 2, (e1[1] + e2[1]) / 2)
        rings.append(frame.to_mm(centre))
    rings = np.array(rings)
    # Keep only rings that belong to the target pattern (near the median).
    if len(rings) > 11:
        med = np.median(rings, axis=0)
        rings = rings[np.argsort(np.linalg.norm(rings - med, axis=1))[:11]]
    if len(rings) != 11:
        sys.exit(f"Expected 11 target circles on blank sheet, found {len(rings)}.")
    # Centre circle = the one closest to the mean of all circles.
    m = rings.mean(axis=0)
    ci = int(np.argmin(np.linalg.norm(rings - m, axis=1)))
    centre = rings[ci]
    others = np.delete(rings, ci, axis=0)
    ang = [(math.degrees(math.atan2(p[1] - centre[1], p[0] - centre[0])) + 15) % 360
           for p in others]
    order = np.argsort(ang)
    targets = {"C": centre.tolist()}
    for n, idx in enumerate(order, start=1):
        targets[str(n)] = others[idx].tolist()
    tpl = {"targets_mm": targets,
           "squares_mm": {k: frame.to_mm(v).tolist() for k, v in find_squares(gray).items()},
           "source_px_per_mm": ppm}
    with open(out_path, "w") as f:
        json.dump(tpl, f, indent=2)
    print(f"Template written: {out_path}")
    for k, v in targets.items():
        print(f"  {k:>2}: x={v[0]:8.3f} mm  y={v[1]:8.3f} mm")
    return tpl


# ---------------------------------------------------------------- dots
def find_blue_dots(img, frame):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (85, 70, 80), (125, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lab, st, cen = cv2.connectedComponentsWithStats(mask)
    min_area = (0.8 ** 2) * math.pi * frame.px_per_mm ** 2 * 0.5  # > ~1 mm^2
    dots = []
    for i in range(1, n):
        if st[i][4] >= min_area:
            dots.append({"px": cen[i], "area_mm2": st[i][4] / frame.px_per_mm ** 2,
                         "label": i})
    return dots, mask


def ring_fit(gray, blue_mask, frame, pred_mm):
    """Fit a fixed-radius circle to the visible (non-blue) dark ring pixels."""
    ppm = frame.px_per_mm
    r_px = RING_RADIUS_MM * ppm
    c = frame.to_px(pred_mm)
    win = int(r_px + 0.8 * ppm)
    x0, y0 = int(c[0]) - win, int(c[1]) - win
    g = gray[y0:y0 + 2 * win, x0:x0 + 2 * win]
    b = blue_mask[y0:y0 + 2 * win, x0:x0 + 2 * win]
    b = cv2.dilate(b, np.ones((5, 5), np.uint8))
    ys, xs = np.nonzero((g < 130) & (b == 0))
    if len(xs) < 15:
        return None, 0
    xs = xs + x0
    ys = ys + y0
    best = (-1, None)
    step = 0.03 * ppm
    rng = np.arange(-0.8 * ppm, 0.8 * ppm + step, step)
    tol = 0.12 * ppm + 1.0
    for dy in rng:
        for dx in rng:
            cx, cy = c[0] + dx, c[1] + dy
            d = np.hypot(xs - cx, ys - cy)
            s = np.count_nonzero(np.abs(d - r_px) < tol)
            if s > best[0]:
                best = (s, (cx, cy))
    return frame.to_mm(best[1]), best[0]


# ---------------------------------------------------------------- analyse
def analyse(path, tpl, overlay_dir):
    img = load_image(path)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    sq = find_squares(gray)
    frame = SheetFrame(sq)
    dots, blue = find_blue_dots(img, frame)
    targets = {k: np.array(v) for k, v in tpl["targets_mm"].items()}

    # Registration check: VT/VB position vs template.
    reg = max(np.linalg.norm(frame.to_mm(sq[k]) - np.array(tpl["squares_mm"][k]))
              for k in ("VT", "VB"))

    rows = []
    used = set()
    for name, t in targets.items():
        best, bd = None, MATCH_RADIUS_MM
        for d in dots:
            dist = np.linalg.norm(frame.to_mm(d["px"]) - t)
            if dist < bd and d["label"] not in used:
                best, bd = d, dist
        row = {"sheet": os.path.basename(path), "target": name,
               "target_x_mm": t[0], "target_y_mm": t[1]}
        if best is None:
            row.update(found=False)
        else:
            used.add(best["label"])
            p = frame.to_mm(best["px"])
            e = p - t
            ring, score = ring_fit(gray, blue, frame, t)
            row.update(found=True, dot_x_mm=p[0], dot_y_mm=p[1],
                       err_x_mm=e[0], err_y_mm=e[1], err_mm=float(np.hypot(*e)),
                       dot_area_mm2=best["area_mm2"],
                       ring_check_mm=(float(np.linalg.norm(ring - t)) if ring is not None else ""),
                       ring_score=score)
        rows.append(row)

    info = {"px_per_mm": frame.px_per_mm, "dpi": frame.px_per_mm * 25.4,
            "rot_deg": frame.rot_deg, "skew_deg": frame.skew_deg,
            "reg_check_mm": reg, "blue_blobs": len(dots),
            "unmatched_blobs": len(dots) - len(used)}

    # Overlay for visual check (crop of target area, 4x zoom in the report).
    vis = img.copy()
    for r in rows:
        tp = frame.to_px((r["target_x_mm"], r["target_y_mm"]))
        cv2.drawMarker(vis, tuple(int(v) for v in tp), (0, 0, 255),
                       cv2.MARKER_CROSS, int(1.2 * frame.px_per_mm), 1)
        cv2.circle(vis, tuple(int(v) for v in tp), int(frame.px_per_mm), (0, 0, 255), 1)
        if r.get("found"):
            dp = frame.to_px((r["dot_x_mm"], r["dot_y_mm"]))
            cv2.drawMarker(vis, tuple(int(v) for v in dp), (0, 140, 0),
                           cv2.MARKER_TILTED_CROSS, int(1.2 * frame.px_per_mm), 1)
            cv2.putText(vis, f'{r["target"]}: {r["err_mm"]:.2f}',
                        tuple(int(v) for v in dp + np.array([15, -15])),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5 * frame.px_per_mm / 12, (0, 0, 200), 1)
    allp = np.array([frame.to_px(t) for t in targets.values()])
    pad = int(8 * frame.px_per_mm)
    x0, y0 = (allp.min(axis=0) - pad).astype(int)
    x1, y1 = (allp.max(axis=0) + pad).astype(int)
    out = os.path.join(overlay_dir, os.path.splitext(os.path.basename(path))[0] + "_overlay.png")
    cv2.imwrite(out, vis[max(y0, 0):y1, max(x0, 0):x1])
    info["overlay"] = out
    return rows, info


def summarise(rows, label, tol, margin):
    expected = sum(r["target"] != "C" for r in rows)
    f = [r for r in rows if r.get("found") and r["target"] != "C"]
    if not f:
        print(f"  {label}: no dots found  FAIL")
        return
    ex = np.array([r["err_x_mm"] for r in f])
    ey = np.array([r["err_y_mm"] for r in f])
    e = np.hypot(ex, ey)
    rx, ry = ex - ex.mean(), ey - ey.mean()
    print(f"  {label}: n={len(f)}  mean |e|={e.mean():.3f}  max |e|={e.max():.3f} mm  "
          f"bias=({ex.mean():+.3f}, {ey.mean():+.3f}) mm  "
          f"spread(std x,y)=({ex.std(ddof=1):.3f}, {ey.std(ddof=1):.3f}) mm  "
          f"max |e - bias|={np.hypot(rx, ry).max():.3f} mm  "
          f"within tol {tol:.3f}: {(e <= tol).sum()}/{len(f)}  "
          f"within tol-margin {tol - margin:.3f}: {(e <= tol - margin).sum()}/{len(f)}  "
          f"{'PASS' if (e <= tol).sum() == expected else 'FAIL'}")  # missing dot = FAIL


def plot(all_rows, sheets, tol, margin, plot_dir, show):
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle
    tgts = [str(i) for i in range(1, 11)]
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(15, 7), gridspec_kw={"width_ratios": [1, 1.3]})
    stats = []
    for i, s in enumerate(sheets):
        col = f"C{i}"
        f = [r for r in all_rows if r["sheet"] == s and r.get("found") and r["target"] != "C"]
        ex = np.array([r["err_x_mm"] for r in f])
        ey = np.array([r["err_y_mm"] for r in f])
        ax.scatter(ex, ey, color=col, s=30, label=s, zorder=3)
        for r in f:
            ax.annotate(r["target"], (r["err_x_mm"], r["err_y_mm"]), xytext=(4, 3),
                        textcoords="offset points", fontsize=7, color=col, zorder=6)
        ax.plot(ex.mean(), ey.mean(), "X", color=col, ms=9, mec="k", alpha=0.8, zorder=2)
        e = {r["target"]: r["err_mm"] for r in f}
        w = 0.8 / len(sheets)
        bx.bar(np.arange(10) + (i - (len(sheets) - 1) / 2) * w,
               [e.get(t, np.nan) for t in tgts], w, color=col, label=s)
        stats.append((s, ex, ey))
    allx = np.concatenate([x for _, x, _ in stats])
    ally = np.concatenate([y for _, _, y in stats])
    ax.plot(allx.mean(), ally.mean(), "X", color="k", ms=10, alpha=0.8, label="mean bias (X)", zorder=2)
    ax.add_patch(Circle((0, 0), tol, fill=False, color="k", lw=1.5, label=f"tol {tol:.3f} mm"))
    ax.add_patch(Circle((0, 0), tol - margin, fill=False, color="k", ls="--", lw=1,
                        label=f"tol - margin {tol - margin:.3f} mm"))
    ax.axhline(0, color="0.8", lw=0.8)
    ax.axvline(0, color="0.8", lw=0.8)
    lim = max(np.abs(np.r_[allx, ally]).max(), tol) * 1.15
    ax.set_xlim(-lim, lim)
    ax.set_ylim(lim, -lim)  # +y down, as on the sheet
    ax.set_aspect("equal")
    ax.set_xlabel("err_x [mm] (+ right)")
    ax.set_ylabel("err_y [mm] (+ down)")
    ax.set_title("Dot error vectors, targets 1-10 (X = mean bias)")
    ax.legend(fontsize=7, loc="lower left")
    bx.axhline(tol, color="k", lw=1.5, label=f"tol {tol:.3f} mm")
    bx.axhline(tol - margin, color="k", ls="--", lw=1, label=f"tol - margin {tol - margin:.3f} mm")
    bx.set_xticks(range(10), tgts)
    bx.set_xlabel("target")
    bx.set_ylabel("|err| [mm]")
    bx.set_title("|err| per target")
    bx.set_ylim(0, max(tol, np.nanmax(np.hypot(allx, ally))) * 1.3)
    bx.legend(fontsize=7, loc="upper left", ncol=2)
    lines = [f"{'sheet':>14} {'n':>2} {'mean|e|':>7} {'max|e|':>6} {'bias x,y':>13} {'std x,y':>11} in tol"]
    for s, ex, ey in stats + [("all", allx, ally)]:
        e = np.hypot(ex, ey)
        lines.append(f"{s[-14:]:>14} {len(e):2d} {e.mean():7.3f} {e.max():6.3f} "
                     f"{ex.mean():+6.3f},{ey.mean():+6.3f} {ex.std(ddof=1):5.3f},{ey.std(ddof=1):5.3f} "
                     f"{(e <= tol).sum()}/{len(e)}")
    fig.text(0.5, 0.01, "\n".join(lines) + "   [mm]", family="monospace", fontsize=8, ha="center",
             va="bottom", bbox=dict(boxstyle="round", fc="white", ec="0.6"))
    fig.tight_layout(rect=(0, 0.03 * len(lines), 1, 1))
    os.makedirs(plot_dir, exist_ok=True)
    png = os.path.join(plot_dir, "accuracy_plot.png")
    fig.savefig(png, dpi=150)
    fig.savefig(os.path.join(plot_dir, "accuracy_plot.pdf"))
    print(f"Plot written: {png}")
    if show:
        try:
            if plt.get_backend().lower() == "agg":
                raise RuntimeError("no interactive backend")
            plt.show()
        except Exception as ex:
            print(f"Cannot show plot ({ex}). Open {png}")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scans", nargs="*")
    ap.add_argument("--make-template", metavar="BLANK")
    ap.add_argument("--template", default="template.json")
    ap.add_argument("--csv", default="results.csv")
    ap.add_argument("--overlay-dir", default=".")
    ap.add_argument("--tol", type=float, default=1.427,
                    help="smallest radial clearance finger <-> crucible [mm]")
    ap.add_argument("--margin", type=float, default=0.16, help="measurement uncertainty [mm]")
    ap.add_argument("--plot-dir", default=".")
    ap.add_argument("--no-show", action="store_true", help="save the plot, do not show it")
    a = ap.parse_args()

    if a.make_template:
        make_template(load_image(a.make_template), a.template)
        if not a.scans:
            return
    with open(a.template) as f:
        tpl = json.load(f)

    all_rows = []
    for s in a.scans:
        rows, info = analyse(s, tpl, a.overlay_dir)
        all_rows += rows
        print(f"\n{os.path.basename(s)}: {info['dpi']:.1f} dpi, rotation {info['rot_deg']:+.2f} deg, "
              f"skew {info['skew_deg']:+.3f} deg, registration check {info['reg_check_mm']:.3f} mm, "
              f"unmatched blue blobs {info['unmatched_blobs']}")
        print(f"  {'tgt':>3} {'err_x':>7} {'err_y':>7} {'|err|':>6} {'ring_chk':>8} result")
        for r in rows:
            if r.get("found"):
                r["pass"] = "PASS" if r["err_mm"] <= a.tol else "FAIL"
                rc = r["ring_check_mm"]
                rc = f"{rc:8.3f}" if rc != "" else "     n/a"
                print(f"  {r['target']:>3} {r['err_x_mm']:+7.3f} {r['err_y_mm']:+7.3f} "
                      f"{r['err_mm']:6.3f} {rc} {r['pass']}")
            else:
                print(f"  {r['target']:>3}  no dot found")
        summarise(rows, "sheet (targets 1-10)", a.tol, a.margin)
    if len(a.scans) > 1:
        print("\nAll sheets:")
        summarise(all_rows, "all (targets 1-10)", a.tol, a.margin)

    keys = ["sheet", "target", "found", "target_x_mm", "target_y_mm", "dot_x_mm", "dot_y_mm",
            "err_x_mm", "err_y_mm", "err_mm", "dot_area_mm2", "ring_check_mm", "ring_score", "pass"]
    with open(a.csv, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
        w.writeheader()
        for r in all_rows:
            w.writerow({k: (round(v, 4) if isinstance(v, float) else v)
                        for k, v in r.items()})
    print(f"\nCSV written: {a.csv}")
    if a.scans:
        plot(all_rows, [os.path.basename(s) for s in a.scans], a.tol, a.margin,
             a.plot_dir, not a.no_show)


if __name__ == "__main__":
    main()
