#!/usr/bin/env python3
"""Audit VIO-to-fusion propagation geometry against metric ground truth.

The report separates scale error from heading/coordinate-frame error.  It does
not alter a replay or apply any alignment to the estimate; GT is converted to
the ENU frame defined by its first sample.
"""
import argparse
import csv
import math
from pathlib import Path

import numpy as np


def load(path):
    a = np.loadtxt(path, comments="#")
    if a.ndim == 1:
        a = a[None, :]
    return a[np.argsort(a[:, 0])]


def yaw(q):
    x, y, z, w = q
    return math.atan2(2.0 * (w * z + x * y),
                      1.0 - 2.0 * (y * y + z * z))


def rot(a):
    c, s = math.cos(a), math.sin(a)
    return np.array(((c, -s), (s, c)))


def enu_from_ecef(a):
    p = a[:, 1:4]
    o = p[0]
    x, y, z = o
    lon = math.atan2(y, x)
    h = math.hypot(x, y)
    e2 = 6.69437999014e-3
    lat = math.atan2(z, h * (1.0 - e2))
    for _ in range(12):
        sl = math.sin(lat)
        n = 6378137.0 / math.sqrt(1.0 - e2 * sl * sl)
        alt = h / math.cos(lat) - n
        lat = math.atan2(z, h * (1.0 - e2 * n / (n + alt)))
    r = np.array((
        (-math.sin(lon), math.cos(lon), 0.0),
        (-math.sin(lat) * math.cos(lon),
         -math.sin(lat) * math.sin(lon), math.cos(lat)),
        (math.cos(lat) * math.cos(lon),
         math.cos(lat) * math.sin(lon), math.sin(lat)),
    ))
    out = a.copy()
    out[:, 1:4] = (r @ (p - o).T).T
    return out


def nearest(a, t):
    i = np.searchsorted(a[:, 0], t)
    i = np.clip(i, 1, len(a) - 1)
    return np.where(np.abs(a[i, 0] - t) < np.abs(a[i - 1, 0] - t), i, i - 1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--vio", type=Path, required=True)
    ap.add_argument("--fusion", type=Path, required=True)
    ap.add_argument("--gt", type=Path, required=True)
    ap.add_argument("--diagnostics", type=Path,
                    help="optional fusion_diagnostics.tsv for active scale")
    ap.add_argument("--window-sec", type=float, default=50.0)
    args = ap.parse_args()
    vio, fusion, gt = load(args.vio), load(args.fusion), load(args.gt)
    if np.median(np.linalg.norm(gt[:, 1:4], axis=1)) > 1.0e6:
        gt = enu_from_ecef(gt)
    vi = nearest(vio, fusion[:, 0])
    # Compare equal-duration increments.  GT is commonly lower-rate than VIO;
    # nearest-neighbour indexing would compare a full GT sample interval with
    # only one VIO increment and falsely report a scale error.
    gt_xy = np.column_stack((
        np.interp(fusion[:, 0], gt[:, 0], gt[:, 1]),
        np.interp(fusion[:, 0], gt[:, 0], gt[:, 2]),
    ))
    scale_t = scale_v = None
    if args.diagnostics:
        with args.diagnostics.open(encoding="utf-8") as stream:
            header = stream.readline().lstrip("# ").rstrip("\n").split("\t")
            drows = list(csv.DictReader(stream, fieldnames=header, delimiter="\t"))
        pairs = [(float(r["timestamp"]), float(r["vio_translation_scale"]))
                 for r in drows if r.get("vio_translation_scale") not in (None, "", "nan")]
        if pairs:
            pairs.sort()
            scale_t = np.asarray([p[0] for p in pairs])
            scale_v = np.asarray([p[1] for p in pairs])
    rows = []
    for k in range(1, len(fusion)):
        v0, v1 = vio[vi[k - 1]], vio[vi[k]]
        f0, f1 = fusion[k - 1], fusion[k]
        g0, g1 = gt_xy[k - 1], gt_xy[k]
        if f1[0] <= f0[0] or abs(f1[0] - v1[0]) > 0.2:
            continue
        dy = yaw(v1[4:8]) - yaw(v0[4:8])
        dy = (dy + math.pi) % (2.0 * math.pi) - math.pi
        # Express VIO translation in the previous VIO heading frame, then in
        # the fused frame.  This is the pose-graph edge model; the active
        # diagnostic scale is applied below when available.
        dv = rot(-yaw(v0[4:8])) @ (v1[1:3] - v0[1:3])
        df = f1[1:3] - f0[1:3]
        dg = g1 - g0
        scale = 1.0
        if scale_t is not None:
            si = np.searchsorted(scale_t, f0[0], side="right") - 1
            si = min(max(si, 0), len(scale_v) - 1)
            scale = scale_v[si]
        pred = scale * (rot(yaw(f0[4:8])) @ dv)
        n = np.linalg.norm(dg)
        if n < 1e-6:
            continue
        tangent = dg / n
        cross_axis = np.array((-tangent[1], tangent[0]))
        rows.append((f1[0], scale, np.linalg.norm(dv), np.linalg.norm(dg),
                     np.dot(pred, tangent), np.dot(pred, cross_axis),
                     np.dot(df - dg, cross_axis),
                     math.degrees(dy)))
    if not rows:
        raise SystemExit("no common samples")
    a = np.asarray(rows)
    print("samples:", len(a))
    print("columns: t scale vio_step gt_step predicted_along predicted_cross fused_gt_cross yaw_increment_deg")
    for start in np.arange(a[0, 0], a[-1, 0] + 1e-9, args.window_sec):
        b = a[(a[:, 0] >= start) & (a[:, 0] < start + args.window_sec)]
        if len(b) < 2:
            continue
        print("window %.3f..%.3f n=%d scale=%.3f vio=%.3f gt=%.3f pred_along=%.3f pred_cross=%.3f fused_gt_cross=%.3f yaw_inc=%.3f" %
              (start, start + args.window_sec, len(b),
               np.mean(b[:, 1]), np.mean(b[:, 2]), np.mean(b[:, 3]),
               np.mean(b[:, 4]), np.mean(b[:, 5]), np.mean(b[:, 6]),
               np.mean(b[:, 7])))


if __name__ == "__main__":
    main()
