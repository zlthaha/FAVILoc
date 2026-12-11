#!/usr/bin/env python3
"""Offline comparison of robust translation/SE(2) geometry models.

This is stage 3A of the covariance work.  It deliberately operates on the
per-measurement diagnostics already emitted by Fusion; no online code or YAML
parameter is changed.  For valid global measurements with a valid predicted
VIO position it fits ``measurement ~= T(prediction)`` using:

* ordinary RANSAC + equal-weight refinement;
* covariance-aware RANSAC + inverse-covariance weighted refinement;
* ordinary and covariance-weighted translation-only models;
* ordinary and covariance-weighted SE(2) models.

The last 30 percent of samples (time ordered) is held out by default.  GT is
used only for evaluation, never for fitting.  This evaluates candidate-level
geometry; point-level covariance-aware Homography/RANSAC still requires raw
match coordinates and is intentionally not claimed here.
"""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np


def finite(row, key):
    try:
        value = float(row.get(key, "nan"))
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def load_diagnostics(path, source):
    with Path(path).open("r", encoding="utf-8") as stream:
        header = stream.readline().lstrip("# ").rstrip("\n").split("\t")
        rows = []
        for raw in csv.DictReader(stream, fieldnames=header, delimiter="\t"):
            if (raw.get("source") or "") != source:
                continue
            try:
                status = int(float(raw.get("matcher_status", "0")))
            except (TypeError, ValueError):
                continue
            if status != 1:
                continue
            values = [finite(raw, key) for key in
                      ("timestamp", "predicted_east_m", "predicted_north_m",
                       "measurement_east_m", "measurement_north_m")]
            if any(value is None for value in values):
                continue
            covariance = np.asarray([
                [finite(raw, "innovation_covariance_ee_m2"),
                 finite(raw, "innovation_covariance_en_m2")],
                [finite(raw, "innovation_covariance_en_m2"),
                 finite(raw, "innovation_covariance_nn_m2")]], dtype=float)
            if not np.all(np.isfinite(covariance)):
                covariance = np.eye(2, dtype=float) * 25.0
            covariance = 0.5 * (covariance + covariance.T)
            covariance += np.eye(2) * 1.0e-6
            rows.append({"timestamp": values[0], "x": np.asarray(values[1:3]),
                         "y": np.asarray(values[3:5]), "cov": covariance})
    rows.sort(key=lambda item: item["timestamp"])
    return rows


def ecef_to_enu(points):
    origin = points[0]
    x, y, z = origin
    lon = math.atan2(y, x)
    horizontal = math.hypot(x, y)
    a, e2 = 6378137.0, 6.6943799901413165e-3
    lat = math.atan2(z, horizontal * (1.0 - e2))
    for _ in range(12):
        sin_lat = math.sin(lat)
        n = a / math.sqrt(1.0 - e2 * sin_lat * sin_lat)
        alt = horizontal / max(1.0e-12, math.cos(lat)) - n
        lat = math.atan2(z, horizontal * (1.0 - e2 * n / max(1.0, n + alt)))
    sl, cl, so, co = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
    rotation = np.asarray([[-so, co, 0.0],
                           [-sl * co, -sl * so, cl],
                           [cl * co, cl * so, sl]])
    return (rotation @ (points - origin).T).T


def load_gt(path):
    values = []
    with Path(path).open("r", encoding="utf-8") as stream:
        for line in stream:
            fields = line.strip().split()
            if not fields or fields[0].startswith("#") or len(fields) < 4:
                continue
            values.append([float(fields[0]), float(fields[1]),
                           float(fields[2]), float(fields[3])])
    if not values:
        raise ValueError("empty GT: {}".format(path))
    values = np.asarray(values, dtype=float)
    order = np.argsort(values[:, 0], kind="stable")
    values = values[order]
    positions = values[:, 1:4]
    if np.median(np.linalg.norm(positions, axis=1)) > 1.0e6:
        positions = ecef_to_enu(positions)
    else:
        positions = positions - positions[0]
    return values[:, 0], positions[:, :2]


def interpolate_gt(timestamps, gt_t, gt_xy):
    result = np.full((len(timestamps), 2), np.nan)
    valid = (timestamps >= gt_t[0]) & (timestamps <= gt_t[-1])
    for axis in range(2):
        result[valid, axis] = np.interp(timestamps[valid], gt_t, gt_xy[:, axis])
    return result, valid


def weighted_translation(x, y, covs, weighted):
    deltas = y - x
    if not weighted:
        return deltas.mean(axis=0)
    information = np.zeros((2, 2)); vector = np.zeros(2)
    for delta, covariance in zip(deltas, covs):
        inv = np.linalg.pinv(covariance)
        information += inv; vector += inv @ delta
    return np.linalg.solve(information + np.eye(2) * 1.0e-9, vector)


def apply_transform(x, model, parameters):
    if model == "translation":
        return x + parameters[:2]
    angle, tx, ty = parameters
    c, s = math.cos(angle), math.sin(angle)
    rotation = np.asarray([[c, -s], [s, c]])
    return (rotation @ x.T).T + np.asarray([tx, ty])


def fit_se2(x, y, covs, weighted):
    if len(x) == 0:
        return np.zeros(3)
    if weighted:
        # Candidate-level approximation: use inverse total variance as the
        # closed-form Procrustes weight.  Full anisotropic point weighting is
        # intentionally left for a future experiment with raw match points.
        weights = np.asarray([1.0 / max(1.0e-6, np.trace(cov)) for cov in covs])
    else:
        weights = np.ones(len(x))
    weights /= max(1.0e-12, weights.sum())
    x_mean = (x * weights[:, None]).sum(axis=0)
    y_mean = (y * weights[:, None]).sum(axis=0)
    centered_x, centered_y = x - x_mean, y - y_mean
    cross = (centered_y * weights[:, None]).T @ centered_x
    u, _, vt = np.linalg.svd(cross)
    rotation = u @ vt
    if np.linalg.det(rotation) < 0:
        u[:, -1] *= -1.0
        rotation = u @ vt
    angle = math.atan2(rotation[1, 0], rotation[0, 0])
    translation = y_mean - rotation @ x_mean
    return np.asarray([angle, translation[0], translation[1]])


def residuals(x, y, covs, model, parameters, weighted):
    error = y - apply_transform(x, model, parameters)
    if not weighted:
        return np.linalg.norm(error, axis=1)
    return np.asarray([math.sqrt(max(0.0, e @ np.linalg.pinv(c) @ e))
                       for e, c in zip(error, covs)])


def ransac_fit(x, y, covs, model, weighted, threshold, seed):
    if len(x) < (1 if model == "translation" else 2):
        return None, np.zeros(len(x), dtype=bool)
    rng = np.random.default_rng(seed)
    sample_size = 1 if model == "translation" else 2
    best_mask, best_score, best_params = None, -1.0, None
    # A bounded deterministic budget keeps cross-validation practical for
    # prediction streams with thousands of rows.  More iterations do not
    # materially change this diagnostic because the candidate population is
    # already temporally ordered and the fit is refined after consensus.
    iterations = min(180, max(60, int(math.sqrt(len(x)) * 8)))
    for _ in range(iterations):
        indices = rng.choice(len(x), sample_size, replace=False)
        if model == "translation":
            params = weighted_translation(x[indices], y[indices], covs[indices], weighted)
        else:
            if np.linalg.norm(x[indices[1]] - x[indices[0]]) < 1.0:
                continue
            params = fit_se2(x[indices], y[indices], covs[indices], weighted)
        distance = residuals(x, y, covs, model, params, weighted)
        mask = distance <= threshold
        score = float(mask.sum()) if not weighted else float(np.sum(1.0 / (1.0 + distance[mask] ** 2)))
        if score > best_score:
            best_mask, best_score, best_params = mask, score, params
    if best_mask is None or best_mask.sum() < sample_size:
        best_mask = np.ones(len(x), dtype=bool)
    if model == "translation":
        params = weighted_translation(x[best_mask], y[best_mask], covs[best_mask], weighted)
    else:
        params = fit_se2(x[best_mask], y[best_mask], covs[best_mask], weighted)
    return params, best_mask


def evaluate(name, train_x, train_y, train_covs, test_x, test_y, test_gt,
             model, weighted, threshold, seed):
    parameters, mask = ransac_fit(train_x, train_y, train_covs, model,
                                   weighted, threshold, seed)
    train_prediction = apply_transform(train_x, model, parameters)
    prediction = apply_transform(test_x, model, parameters)
    fit_error = np.linalg.norm(train_y - train_prediction, axis=1)
    gt_error = np.linalg.norm(prediction - test_gt, axis=1)
    def stats(values):
        return {"rmse_m": float(np.sqrt(np.mean(values ** 2))),
                "median_m": float(np.median(values)),
                "p90_m": float(np.percentile(values, 90)),
                "max_m": float(np.max(values))}
    return {"model": name, "fit_inliers": int(mask.sum()),
            "fit_inlier_ratio": float(mask.mean()), "fit": stats(fit_error),
            "heldout_gt": stats(gt_error),
            "parameters": ([float(v) for v in parameters] if parameters is not None else None)}


def make_splits(rows, mode, fractions, spatial_grid):
    """Return deterministic (label, train_indices, test_indices) splits."""
    count = len(rows)
    if mode == "temporal":
        for fraction in fractions:
            split = int(round(count * (1.0 - fraction)))
            split = min(max(split, 4), count - 2)
            yield "temporal_holdout_{:.2f}".format(fraction), np.arange(split), np.arange(split, count)
        return
    points = np.asarray([row["x"] for row in rows])
    low, high = points.min(axis=0), points.max(axis=0)
    span = np.maximum(high - low, 1.0e-9)
    grid = np.floor((points - low) / span * spatial_grid).astype(int)
    grid = np.clip(grid, 0, spatial_grid - 1)
    for ix in range(spatial_grid):
        for iy in range(spatial_grid):
            test = np.flatnonzero((grid[:, 0] == ix) & (grid[:, 1] == iy))
            train = np.flatnonzero(~((grid[:, 0] == ix) & (grid[:, 1] == iy)))
            if len(test) < 4 or len(train) < 4:
                continue
            yield "spatial_block_{}x{}_of_{}".format(ix, iy, spatial_grid), train, test


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--diagnostics", required=True)
    parser.add_argument("--gt", required=True)
    parser.add_argument("--source", default="global", choices=["global", "prediction"])
    parser.add_argument("--holdout-fraction", type=float, default=0.30,
                        help="legacy single temporal holdout fraction")
    parser.add_argument("--holdout-fractions", default=None,
                        help="comma-separated temporal holdout fractions, e.g. 0.2,0.3,0.4")
    parser.add_argument("--validation", choices=["temporal", "spatial", "both"],
                        default="temporal")
    parser.add_argument("--spatial-grid", type=int, default=4,
                        help="number of blocks per axis for spatial validation")
    parser.add_argument("--ransac-threshold-m", type=float, default=8.0,
                        help="Euclidean metres, or Mahalanobis sigma for weighted RANSAC")
    parser.add_argument("--seed", type=int, default=3)
    parser.add_argument("--output-json", required=True)
    parser.add_argument("--output-tsv")
    args = parser.parse_args()
    rows = load_diagnostics(args.diagnostics, args.source)
    if len(rows) < 8:
        raise SystemExit("not enough valid {} rows with prediction and measurement: {}".format(args.source, len(rows)))
    gt_t, gt_xy = load_gt(args.gt)
    timestamps = np.asarray([r["timestamp"] for r in rows])
    gt, valid = interpolate_gt(timestamps, gt_t, gt_xy)
    rows = [r for r, keep in zip(rows, valid) if keep]
    if len(rows) < 8:
        raise SystemExit("not enough rows overlapping GT")
    results = []
    fractions = ([float(value) for value in args.holdout_fractions.split(",")]
                 if args.holdout_fractions else [args.holdout_fraction])
    modes = (["temporal", "spatial"] if args.validation == "both" else [args.validation])
    split_summaries = []
    for mode in modes:
        for split_label, train_indices, test_indices in make_splits(rows, mode, fractions, args.spatial_grid):
            train = [rows[index] for index in train_indices]
            test = [rows[index] for index in test_indices]
            if len(train) < 4 or len(test) < 2:
                continue
            x = np.asarray([r["x"] for r in train]); y = np.asarray([r["y"] for r in train])
            covs = np.asarray([r["cov"] for r in train])
            tx = np.asarray([r["x"] for r in test]); ty = np.asarray([r["y"] for r in test])
            gt_test, _ = interpolate_gt(np.asarray([r["timestamp"] for r in test]), gt_t, gt_xy)
            split_summaries.append({"split": split_label, "mode": mode,
                                    "train_rows": len(train), "test_rows": len(test)})
            for model in ("translation", "se2"):
                for weighted in (False, True):
                    label = ("covariance_" if weighted else "ordinary_") + model + "_ransac"
                    result = evaluate(label, x, y, covs, tx, ty, gt_test,
                                      model, weighted,
                                      args.ransac_threshold_m if not weighted else 3.0,
                                      args.seed + len(results))
                    result.update({"split": split_label, "validation_mode": mode,
                                   "train_rows": len(train), "test_rows": len(test)})
                    results.append(result)
    if not results:
        raise SystemExit("no usable validation split; reduce --spatial-grid or holdout fraction")
    aggregates = []
    for model in sorted(set(result["model"] for result in results)):
        subset = [result for result in results if result["model"] == model]
        values = np.asarray([result["heldout_gt"]["rmse_m"] for result in subset])
        aggregates.append({"model": model, "split_count": len(subset),
                           "heldout_rmse_mean_m": float(values.mean()),
                           "heldout_rmse_median_m": float(np.median(values)),
                           "heldout_rmse_std_m": float(values.std()),
                           "heldout_rmse_min_m": float(values.min()),
                           "heldout_rmse_max_m": float(values.max())})
    output = {"stage": "3A", "source": args.source, "diagnostics": args.diagnostics,
              "gt": args.gt, "input_rows": len(rows), "validation": args.validation,
              "holdout_fractions": fractions, "spatial_grid": args.spatial_grid,
              "ransac_threshold_m": args.ransac_threshold_m,
              "note": "candidate-level offline comparison; no online behavior changed",
              "splits": split_summaries, "results": results, "aggregates": aggregates}
    Path(args.output_json).write_text(json.dumps(output, indent=2) + "\n", encoding="utf-8")
    if args.output_tsv:
        with Path(args.output_tsv).open("w", encoding="utf-8") as stream:
            stream.write("split\tvalidation_mode\tmodel\ttrain_rows\ttest_rows\tfit_inliers\tfit_inlier_ratio\tfit_rmse_m\theldout_rmse_m\theldout_median_m\theldout_p90_m\theldout_max_m\n")
            for result in results:
                stream.write("{split}\t{mode}\t{model}\t{train}\t{test}\t{fit_inliers}\t{fit_inlier_ratio:.6f}\t{fit_rmse:.6f}\t{rmse:.6f}\t{median:.6f}\t{p90:.6f}\t{maximum:.6f}\n".format(
                    split=result["split"], mode=result["validation_mode"], model=result["model"],
                    train=result["train_rows"], test=result["test_rows"],
                    fit_inliers=result["fit_inliers"],
                    fit_inlier_ratio=result["fit_inlier_ratio"], fit_rmse=result["fit"]["rmse_m"],
                    rmse=result["heldout_gt"]["rmse_m"], median=result["heldout_gt"]["median_m"],
                    p90=result["heldout_gt"]["p90_m"], maximum=result["heldout_gt"]["max_m"]))
    for aggregate in aggregates:
        print("{:<28} splits={} RMSE mean/median={:.3f}/{:.3f} m range=[{:.3f},{:.3f}]".format(
            aggregate["model"], aggregate["split_count"], aggregate["heldout_rmse_mean_m"],
            aggregate["heldout_rmse_median_m"], aggregate["heldout_rmse_min_m"],
            aggregate["heldout_rmse_max_m"]))


if __name__ == "__main__":
    main()
