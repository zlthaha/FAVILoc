#!/usr/bin/env python3
"""Offline point-level geometry comparison for Matcher raw-match TSV files.

The input is the optional one-row-per-match file emitted by LooseVprMatcher.
Rows are grouped by ``vio_epoch``, timestamp, ``query_id`` and
``candidate_evaluation_index``.  For each
candidate this tool compares ordinary RANSAC Homography and similarity
(Procrustes) fits with an uncertainty-weighted variant.  The current TSV has
no calibrated per-feature covariance, so the weighted variant uses a
conservative score-derived pixel variance (LightGlue score -> sigma).  This is
diagnostic only and never changes online matching decisions.
"""
import argparse, csv, json, math
from collections import defaultdict
from pathlib import Path
import numpy as np

try:
    import cv2
except ImportError as exc:  # pragma: no cover
    raise SystemExit("OpenCV (cv2) is required") from exc


def f(row, key, default=np.nan):
    try:
        return float(row.get(key, default))
    except (TypeError, ValueError):
        return default


def load_rows(path):
    with Path(path).open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader((line for line in stream if not line.startswith("#")), delimiter="\t"))
    required = {"query_id", "query_x_px", "query_y_px", "satellite_x_px", "satellite_y_px"}
    missing = required.difference(rows[0]) if rows else required
    if missing:
        raise ValueError("missing columns: " + ", ".join(sorted(missing)))
    return rows


def point_arrays(rows):
    q, s, w = [], [], []
    for r in rows:
        x, y, u, v = (f(r, k) for k in ("query_x_px", "query_y_px", "satellite_x_px", "satellite_y_px"))
        if not np.all(np.isfinite([x, y, u, v])):
            continue
        score = f(r, "lightglue_score", np.nan)
        # Scores are confidence indicators, not calibrated probabilities. Keep
        # a bounded floor so one high-score match cannot dominate the fit.
        sigma = max(0.5, 3.0 * (1.0 - min(1.0, max(0.0, score)))) if np.isfinite(score) else 2.0
        q.append((x, y)); s.append((u, v)); w.append(1.0 / (sigma * sigma))
    return np.asarray(q, float), np.asarray(s, float), np.asarray(w, float)


def weighted_homography(q, s, weights):
    a = []
    for (x, y), (u, v), weight in zip(q, s, weights):
        sw = math.sqrt(max(weight, 1e-12))
        a += [sw*np.array([-x, -y, -1, 0, 0, 0, u*x, u*y, u]),
              sw*np.array([0, 0, 0, -x, -y, -1, v*x, v*y, v])]
    _, _, vt = np.linalg.svd(np.asarray(a), full_matrices=False)
    h = vt[-1].reshape(3, 3)
    return h / h[2, 2] if abs(h[2, 2]) > 1e-12 else None


def homography_fit(q, s, weighted=False, weights=None):
    if len(q) < 4:
        return None, np.full(len(q), np.nan)
    if not weighted:
        h, mask = cv2.findHomography(q.astype(np.float32), s.astype(np.float32), cv2.RANSAC, 3.0)
        if h is None:
            return None, np.full(len(q), np.nan)
    else:
        # Deterministic covariance-aware RANSAC. Hypotheses minimize truncated
        # Mahalanobis residual; the winning support is refined by weighted DLT.
        rng, probabilities = np.random.default_rng(0), weights / weights.sum()
        best, best_support, best_cost = None, None, np.inf
        sigma = np.sqrt(1.0 / weights)
        for _ in range(500):
            indices = rng.choice(len(q), 4, replace=False, p=probabilities)
            trial = weighted_homography(q[indices], s[indices], weights[indices])
            if trial is None: continue
            pred = cv2.perspectiveTransform(q.reshape(-1, 1, 2).astype(np.float32), trial).reshape(-1, 2)
            normalized = np.linalg.norm(pred - s, axis=1) / sigma
            support = normalized <= 3.0
            cost = np.minimum(normalized * normalized, 9.0).sum()
            if support.sum() >= 4 and cost < best_cost:
                best, best_support, best_cost = trial, support, cost
        if best is None: return None, np.full(len(q), np.nan)
        h = weighted_homography(q[best_support], s[best_support], weights[best_support])
    pred = cv2.perspectiveTransform(q.reshape(-1, 1, 2).astype(np.float32), h).reshape(-1, 2)
    return h, np.linalg.norm(pred - s, axis=1)


def procrustes_fit(q, s, weighted=False, weights=None):
    if len(q) < 2: return None, np.full(len(q), np.nan)
    ww = np.asarray(weights if weighted and weights is not None else np.ones(len(q)), float)
    ww = ww / max(ww.sum(), 1e-12)
    cq, cs = (ww[:, None] * q).sum(0), (ww[:, None] * s).sum(0)
    x, y = q - cq, s - cs
    cov = (ww[:, None] * x).T @ y
    u, d, vt = np.linalg.svd(cov)
    r = u @ vt
    if np.linalg.det(r) < 0:
        vt[-1] *= -1; r = u @ vt
    den = (ww * (x * x).sum(1)).sum()
    scale = float((d.sum() / den) if den > 1e-12 else 1.0)
    t = cs - scale * (r @ cq)
    pred = (scale * (r @ q.T)).T + t
    return (scale, r, t), np.linalg.norm(pred - s, axis=1)


def load_gt(path):
    a = []
    for line in Path(path).read_text().splitlines():
        p = line.split()
        if len(p) >= 4 and not p[0].startswith("#"):
            a.append([float(p[0]), float(p[1]), float(p[2]), float(p[3])])
    a = np.asarray(a)
    if len(a) == 0: raise ValueError("empty GT")
    xyz = a[:, 1:4]
    # ECEF -> local ENU; small coordinates are already ENU.
    o, rot = None, None
    if np.median(np.linalg.norm(xyz, axis=1)) > 1e6:
        o = xyz[0]; lon, lat = math.atan2(o[1], o[0]), math.atan2(o[2], math.hypot(o[0], o[1]))
        sl, cl, so, co = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
        rot = np.array([[-so, co, 0], [-sl*co, -sl*so, cl]])
        xyz = (rot @ (xyz - o).T).T
    return a[:, 0], xyz[:, :2], o, rot


def geodetic_ecef(lon_deg, lat_deg):
    lon, lat = math.radians(lon_deg), math.radians(lat_deg)
    a, e2 = 6378137.0, 6.6943799901413165e-3
    n = a / math.sqrt(1.0 - e2 * math.sin(lat)**2)
    return np.array([n*math.cos(lat)*math.cos(lon), n*math.cos(lat)*math.sin(lon),
                     n*(1.0-e2)*math.sin(lat)])


def mapped_principal(model, first):
    p = np.array([[[f(first, "query_principal_x_px"), f(first, "query_principal_y_px")]]], np.float32)
    if isinstance(model, np.ndarray):
        return cv2.perspectiveTransform(p, model).reshape(2)
    scale, rotation, translation = model
    return scale * (rotation @ p.reshape(2)) + translation


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--matches", required=True, help="raw-match TSV")
    ap.add_argument("--output", help="candidate summary TSV (default: stdout)")
    ap.add_argument("--output-json", help="optional JSON summary path")
    ap.add_argument("--gt", help="optional TUM/ECEF GT for candidate position errors")
    args = ap.parse_args()
    rows = load_rows(args.matches)
    groups = defaultdict(list)
    for r in rows:
        groups[(r.get("vio_epoch", ""), r.get("timestamp", ""),
                r.get("query_id", ""),
                r.get("candidate_evaluation_index", r.get("tile_id", "")))].append(r)
    gt_t, gt_xy, gt_origin, gt_rot = load_gt(args.gt) if args.gt else (None, None, None, None)
    fields = ["vio_epoch", "timestamp", "query_id", "candidate", "tile_id", "source", "retrieval_rank", "points",
              "h_std_rmse_px", "h_cov_rmse_px", "sim_std_rmse_px", "sim_cov_rmse_px",
              "h_std_inliers_3px", "h_cov_inliers_3px", "candidate_gt_error_m",
              "h_std_gt_error_m", "h_cov_gt_error_m", "sim_std_gt_error_m", "sim_cov_gt_error_m"]
    out = []
    for (epoch, timestamp, qid, candidate), rs in groups.items():
        q, s, w = point_arrays(rs)
        hs, er_hs = homography_fit(q, s); hc, er_hc = homography_fit(q, s, True, w)
        ps, er_ps = procrustes_fit(q, s); pc, er_pc = procrustes_fit(q, s, True, w)
        first = rs[0]; errors = [np.nan] * 5
        if gt_t is not None:
            t = f(first, "timestamp")
            lon, lat = f(first, "longitude_deg"), f(first, "latitude_deg")
            if np.isfinite(t) and gt_t[0] <= t <= gt_t[-1] and gt_origin is not None and np.all(np.isfinite([lon, lat])):
                g = np.array([np.interp(t, gt_t, gt_xy[:, 0]), np.interp(t, gt_t, gt_xy[:, 1])])
                c = gt_rot @ (geodetic_ecef(lon, lat) - gt_origin)
                j = np.array([[f(first, "pixel_to_enu_00_m_per_px"), f(first, "pixel_to_enu_01_m_per_px")],
                              [f(first, "pixel_to_enu_10_m_per_px"), f(first, "pixel_to_enu_11_m_per_px")]])
                old = np.array([f(first, "mapped_principal_x_px"), f(first, "mapped_principal_y_px")])
                errors[0] = np.linalg.norm(c[:2] - g)
                if np.all(np.isfinite(j)) and np.all(np.isfinite(old)):
                    for i, model in enumerate((hs, hc, ps, pc), 1):
                        if model is not None:
                            errors[i] = np.linalg.norm(c[:2] + j @ (mapped_principal(model, first) - old) - g)
        out.append([epoch, timestamp, qid, candidate, first.get("tile_id", ""), first.get("source", ""), first.get("retrieval_rank", ""), len(q),
                    np.sqrt(np.nanmean(er_hs**2)) if hs is not None else np.nan,
                    np.sqrt(np.nanmean(er_hc**2)) if hc is not None else np.nan,
                    np.sqrt(np.nanmean(er_ps**2)) if ps is not None else np.nan,
                    np.sqrt(np.nanmean(er_pc**2)) if pc is not None else np.nan,
                    int(np.sum(er_hs <= 3.0)) if hs is not None else 0,
                    int(np.sum(er_hc <= 3.0)) if hc is not None else 0, *errors])
    stream = open(args.output, "w", newline="", encoding="utf-8") if args.output else None
    writer = csv.writer(stream or __import__("sys").stdout, delimiter="\t"); writer.writerow(fields); writer.writerows(out)
    if stream: stream.close()
    if args.output_json:
        Path(args.output_json).write_text(
            json.dumps({"input_rows": len(rows), "candidates": out,
                        "fields": fields}, indent=2, allow_nan=True),
            encoding="utf-8")
    print(json.dumps({"input_rows": len(rows), "candidates": len(out), "output": args.output or "stdout"}))


if __name__ == "__main__": main()
