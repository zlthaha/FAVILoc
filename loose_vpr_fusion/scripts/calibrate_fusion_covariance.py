#!/usr/bin/env python3
"""Calibrate raw Matcher ENU covariance against an ECEF/TUM ground truth.

The estimator is intentionally not modified by this tool.  It fits the
small, interpretable model

    R_cal = alpha[source] * R_matcher + beta[source] * I

on a deterministic calibration subset and evaluates the result on a disjoint
query-id hold-out subset.  The output can be used to decide whether a later
runtime covariance update is justified.

Diagnostics schema version 2 is required.  Its historical ``reported_*``
column names now explicitly mean raw Matcher covariance rotated into the
Fusion ENU origin, before Fusion-side sigma floors or repeated-tile inflation.
"""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

try:
    from scipy.optimize import minimize
except ImportError:  # Keep the offline tool usable with ROS's system Python.
    minimize = None


CHI2_Q1 = 1.0
CHI2_Q2 = 4.0
CHI2_Q99 = 9.210340371976184


def ecef_origin_rotation(origin_ecef):
    x, y, z = origin_ecef
    longitude = math.atan2(y, x)
    horizontal = math.hypot(x, y)
    semi_major = 6378137.0
    eccentricity_squared = 6.69437999014e-3
    latitude = math.atan2(z, horizontal * (1.0 - eccentricity_squared))
    for _ in range(12):
        sin_latitude = math.sin(latitude)
        prime_vertical = semi_major / math.sqrt(
            1.0 - eccentricity_squared * sin_latitude * sin_latitude
        )
        altitude = horizontal / math.cos(latitude) - prime_vertical
        latitude = math.atan2(
            z,
            horizontal
            * (1.0 - eccentricity_squared * prime_vertical / (prime_vertical + altitude)),
        )
    sin_latitude = math.sin(latitude)
    cos_latitude = math.cos(latitude)
    sin_longitude = math.sin(longitude)
    cos_longitude = math.cos(longitude)
    return np.asarray(
        [
            [-sin_longitude, cos_longitude, 0.0],
            [
                -sin_latitude * cos_longitude,
                -sin_latitude * sin_longitude,
                cos_latitude,
            ],
            [
                cos_latitude * cos_longitude,
                cos_latitude * sin_longitude,
                sin_latitude,
            ],
        ],
        dtype=np.float64,
    )


def load_ground_truth(path):
    rows = []
    with path.open("r", encoding="utf-8") as stream:
        for line_number, line in enumerate(stream, 1):
            stripped = line.strip()
            if not stripped or stripped.startswith("#"):
                continue
            try:
                row = [float(value) for value in stripped.split()]
            except ValueError as exception:
                raise ValueError(
                    "{}:{} is not numeric".format(path, line_number)
                ) from exception
            if len(row) < 4:
                raise ValueError("{}:{} has fewer than four columns".format(path, line_number))
            rows.append(row)
    if not rows:
        raise ValueError("ground truth is empty: {}".format(path))
    data = np.asarray(rows, dtype=np.float64)
    timestamps = data[:, 0]
    positions = data[:, 1:4]
    if np.median(np.linalg.norm(positions, axis=1)) > 1.0e6:
        origin = positions[0].copy()
        positions = (ecef_origin_rotation(origin) @ (positions - origin).T).T
    order = np.argsort(timestamps, kind="stable")
    timestamps = timestamps[order]
    positions = positions[order]
    keep = np.ones(timestamps.size, dtype=bool)
    keep[:-1] = timestamps[:-1] != timestamps[1:]
    return timestamps[keep], positions[keep]


def interpolate_positions(query_timestamps, reference_timestamps, reference_positions):
    result = np.empty((query_timestamps.size, reference_positions.shape[1]))
    for dimension in range(reference_positions.shape[1]):
        result[:, dimension] = np.interp(
            query_timestamps, reference_timestamps, reference_positions[:, dimension]
        )
    return result


def finite_float(row, name):
    try:
        value = float(row[name])
    except (KeyError, TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def finite_int(row, name, default=0):
    value = finite_float(row, name)
    return int(value) if value is not None else default


def load_measurements(path, gt_timestamps, gt_positions, offset_sec):
    required = {
        "timestamp",
        "query_id",
        "source",
        "matcher_status",
        "measurement_east_m",
        "measurement_north_m",
        "reported_covariance_ee_m2",
        "reported_covariance_en_m2",
        "reported_covariance_nn_m2",
        "covariance_semantics_version",
        "accepted",
    }
    rows = []
    with path.open("r", encoding="utf-8") as stream:
        header_line = stream.readline().lstrip("# ").rstrip("\n")
        header = header_line.split("\t")
        missing = sorted(required.difference(header))
        if missing:
            raise ValueError("diagnostics missing fields: {}".format(", ".join(missing)))
        for row in csv.DictReader(stream, fieldnames=header, delimiter="\t"):
            try:
                if int(row["matcher_status"]) != 1:
                    continue
                timestamp = finite_float(row, "timestamp")
                query_id = int(row["query_id"])
                east = finite_float(row, "measurement_east_m")
                north = finite_float(row, "measurement_north_m")
                ee = finite_float(row, "reported_covariance_ee_m2")
                en = finite_float(row, "reported_covariance_en_m2")
                nn = finite_float(row, "reported_covariance_nn_m2")
                accepted = int(row["accepted"]) != 0
                covariance_semantics_version = int(
                    row["covariance_semantics_version"]
                )
            except (TypeError, ValueError):
                continue
            if covariance_semantics_version != 2:
                raise ValueError(
                    "diagnostics covariance semantics version {} is unsupported; "
                    "replay the fixed input with the current Fusion node".format(
                        covariance_semantics_version
                    )
                )
            if any(value is None for value in (timestamp, east, north, ee, en, nn)):
                continue
            covariance = np.asarray([[ee, en], [en, nn]], dtype=np.float64)
            if not np.all(np.isfinite(covariance)):
                continue
            covariance = 0.5 * (covariance + covariance.T)
            eigenvalues = np.linalg.eigvalsh(covariance)
            if eigenvalues[0] <= 0.0:
                continue
            rows.append(
                {
                    "timestamp": timestamp,
                    "query_id": query_id,
                    "source": str(row["source"]),
                    "accepted": accepted,
                    "position": np.asarray([east, north], dtype=np.float64),
                    "covariance": covariance,
                    # Retain optional Matcher-quality diagnostics for offline
                    # subset analysis. Older files safely fall back to zero/None.
                    "candidate_count": finite_int(row, "candidate_count"),
                    "raw_match_count": finite_int(row, "raw_match_count"),
                    "inlier_count": finite_int(row, "inlier_count"),
                    "inlier_ratio": finite_float(row, "inlier_ratio"),
                    "reprojection_rmse_px": finite_float(
                        row, "reprojection_rmse_px"
                    ),
                    "inlier_coverage": finite_float(row, "inlier_coverage"),
                }
            )
    if not rows:
        raise ValueError("no finite valid measurements in {}".format(path))
    timestamps = np.asarray([row["timestamp"] + offset_sec for row in rows])
    if np.any(timestamps < gt_timestamps[0]) or np.any(timestamps > gt_timestamps[-1]):
        raise ValueError(
            "diagnostic timestamps fall outside ground-truth support after applying "
            "the requested offset"
        )
    reference_xy = interpolate_positions(timestamps, gt_timestamps, gt_positions[:, :2])
    for row, reference in zip(rows, reference_xy):
        row["error"] = row["position"] - reference
    return rows


def covariance_for(parameters, raw_covariance):
    alpha = math.exp(float(parameters[0]))
    beta = math.exp(float(parameters[1]))
    covariance = alpha * raw_covariance + beta * np.eye(2)
    covariance = 0.5 * (covariance + covariance.T)
    return covariance


def gaussian_nll(parameters, rows):
    total = 0.0
    try:
        for row in rows:
            covariance = covariance_for(parameters, row["covariance"])
            sign, log_determinant = np.linalg.slogdet(covariance)
            if sign <= 0.0 or not math.isfinite(log_determinant):
                return 1.0e100
            residual = row["error"]
            total += float(residual @ np.linalg.solve(covariance, residual))
            total += log_determinant + 2.0 * math.log(2.0 * math.pi)
    except (FloatingPointError, np.linalg.LinAlgError, OverflowError):
        return 1.0e100
    return total / max(1, len(rows))


def gaussian_nll_vectorized(parameters, covariance, errors):
    """Vectorized 2-D NLL used by the SciPy-free fallback search."""
    alpha = math.exp(float(parameters[0]))
    beta = math.exp(float(parameters[1]))
    a = alpha * covariance[:, 0, 0] + beta
    b = alpha * covariance[:, 0, 1]
    c = alpha * covariance[:, 1, 1] + beta
    determinant = a * c - b * b
    if np.any(~np.isfinite(determinant)) or np.any(determinant <= 0.0):
        return 1.0e100
    east = errors[:, 0]
    north = errors[:, 1]
    squared_mahalanobis = (
        c * east * east - 2.0 * b * east * north + a * north * north
    ) / determinant
    if np.any(~np.isfinite(squared_mahalanobis)):
        return 1.0e100
    return float(
        np.mean(squared_mahalanobis + np.log(determinant) + 2.0 * math.log(2.0 * math.pi))
    )


def fit_calibration(rows):
    if len(rows) < 8:
        return 1.0, 0.0, False
    starts = (
        (0.0, math.log(1.0e-6)),
        (math.log(0.5), math.log(1.0)),
        (math.log(2.0), math.log(4.0)),
    )
    best = None
    bounds = [(-6.90775527898, 6.90775527898), (-13.815510558, 9.210340372)]
    if minimize is None:
        # Avoid making SciPy a ROS-package dependency.  The two-dimensional
        # parameter space is cheap to evaluate for this offline tool.
        best_parameters = np.asarray(starts[0], dtype=np.float64)
        covariance = np.asarray([row["covariance"] for row in rows], dtype=np.float64)
        errors = np.asarray([row["error"] for row in rows], dtype=np.float64)
        best_value = gaussian_nll_vectorized(best_parameters, covariance, errors)
        search_bounds = list(bounds)
        for grid_size in (65, 49, 49):
            log_alpha = np.linspace(search_bounds[0][0], search_bounds[0][1], grid_size)
            log_beta = np.linspace(search_bounds[1][0], search_bounds[1][1], grid_size)
            for alpha_value in log_alpha:
                for beta_value in log_beta:
                    parameters = np.asarray([alpha_value, beta_value], dtype=np.float64)
                    value = gaussian_nll_vectorized(parameters, covariance, errors)
                    if value < best_value:
                        best_value = value
                        best_parameters = parameters
            half_alpha = (search_bounds[0][1] - search_bounds[0][0]) / (2.0 * (grid_size - 1))
            half_beta = (search_bounds[1][1] - search_bounds[1][0]) / (2.0 * (grid_size - 1))
            search_bounds = [
                (
                    max(bounds[0][0], best_parameters[0] - half_alpha),
                    min(bounds[0][1], best_parameters[0] + half_alpha),
                ),
                (
                    max(bounds[1][0], best_parameters[1] - half_beta),
                    min(bounds[1][1], best_parameters[1] + half_beta),
                ),
            ]
        return math.exp(float(best_parameters[0])), math.exp(float(best_parameters[1])), True

    for start in starts:
        result = minimize(
            gaussian_nll,
            np.asarray(start, dtype=np.float64),
            args=(rows,),
            method="L-BFGS-B",
            bounds=bounds,
            options={"maxiter": 500, "ftol": 1.0e-12},
        )
        if result.success or math.isfinite(result.fun):
            if best is None or result.fun < best.fun:
                best = result
    if best is None:
        return 1.0, 0.0, False
    return math.exp(float(best.x[0])), math.exp(float(best.x[1])), True


def metrics(rows, alpha, beta):
    if not rows:
        return {"count": 0}
    squared_errors = []
    mahalanobis = []
    nll_values = []
    for row in rows:
        error = row["error"]
        squared_errors.append(float(error @ error))
        covariance = alpha * row["covariance"] + beta * np.eye(2)
        covariance = 0.5 * (covariance + covariance.T)
        sign, log_determinant = np.linalg.slogdet(covariance)
        if sign <= 0.0:
            continue
        q = float(error @ np.linalg.solve(covariance, error))
        mahalanobis.append(q)
        nll_values.append(0.5 * (q + log_determinant + 2.0 * math.log(2.0 * math.pi)))
    errors = np.sqrt(np.asarray(squared_errors, dtype=np.float64))
    q = np.asarray(mahalanobis, dtype=np.float64)
    return {
        "count": int(len(rows)),
        "accepted_count": int(sum(row["accepted"] for row in rows)),
        "rmse_m": float(math.sqrt(np.mean(errors * errors))),
        "median_error_m": float(np.median(errors)),
        "p90_error_m": float(np.quantile(errors, 0.90)),
        "p95_error_m": float(np.quantile(errors, 0.95)),
        "mean_mahalanobis2": float(np.mean(q)),
        "median_mahalanobis2": float(np.median(q)),
        "p95_mahalanobis2": float(np.quantile(q, 0.95)),
        "coverage_q1": float(np.mean(q <= CHI2_Q1)),
        "coverage_q4": float(np.mean(q <= CHI2_Q2)),
        "coverage_q99": float(np.mean(q <= CHI2_Q99)),
        "mean_nll": float(np.mean(nll_values)),
    }


def split_rows(rows, holdout_stride):
    if holdout_stride <= 1:
        return rows, []
    calibration = [row for row in rows if row["query_id"] % holdout_stride != 0]
    holdout = [row for row in rows if row["query_id"] % holdout_stride == 0]
    return calibration, holdout


def time_block_cross_validation(rows, block_count):
    """Fit on all but one contiguous time block and evaluate the held block."""
    if block_count <= 1 or len(rows) < block_count:
        return {"block_count": 0, "folds": []}
    order = np.argsort(
        np.asarray([row["timestamp"] for row in rows], dtype=np.float64), kind="stable"
    )
    blocks = np.array_split(order, block_count)
    folds = []
    for block_index, held_indices in enumerate(blocks):
        held_set = set(int(index) for index in held_indices)
        train_rows = [row for index, row in enumerate(rows) if index not in held_set]
        held_rows = [row for index, row in enumerate(rows) if index in held_set]
        alpha, beta, fitted = fit_calibration(train_rows)
        fold = {
            "block_index": block_index,
            "train_count": len(train_rows),
            "holdout_count": len(held_rows),
            "fit_success": fitted,
            "alpha": alpha,
            "beta_m2": beta,
            "time_start": float(held_rows[0]["timestamp"]),
            "time_end": float(held_rows[-1]["timestamp"]),
            "holdout": metrics(held_rows, alpha, beta),
        }
        folds.append(fold)
    alpha_values = np.asarray([fold["alpha"] for fold in folds], dtype=np.float64)
    beta_values = np.asarray([fold["beta_m2"] for fold in folds], dtype=np.float64)
    return {
        "block_count": block_count,
        "alpha_median": float(np.median(alpha_values)),
        "alpha_min": float(np.min(alpha_values)),
        "alpha_max": float(np.max(alpha_values)),
        "beta_m2_median": float(np.median(beta_values)),
        "beta_m2_min": float(np.min(beta_values)),
        "beta_m2_max": float(np.max(beta_values)),
        "folds": folds,
    }


def json_safe(value):
    if isinstance(value, dict):
        return {key: json_safe(item) for key, item in value.items()}
    if isinstance(value, list):
        return [json_safe(item) for item in value]
    if isinstance(value, (np.integer,)):
        return int(value)
    if isinstance(value, (np.floating,)):
        return float(value)
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--diagnostics", type=Path, required=True)
    parser.add_argument("--gt", type=Path, required=True)
    parser.add_argument("--output-json", type=Path)
    parser.add_argument("--output-tsv", type=Path)
    parser.add_argument("--offset", type=float, default=0.0)
    parser.add_argument(
        "--holdout-stride",
        type=int,
        default=5,
        help="Every Nth query ID is held out; use 0/1 to disable hold-out.",
    )
    parser.add_argument(
        "--time-blocks",
        type=int,
        default=0,
        help="Optional contiguous leave-one-time-block-out validation (for example 3).",
    )
    args = parser.parse_args()
    if args.holdout_stride < 0:
        parser.error("--holdout-stride must be non-negative")
    if args.time_blocks < 0:
        parser.error("--time-blocks must be non-negative")

    gt_timestamps, gt_positions = load_ground_truth(args.gt)
    rows = load_measurements(
        args.diagnostics, gt_timestamps, gt_positions, args.offset
    )
    sources = sorted({row["source"] for row in rows})
    report = {
        "schema_version": 1,
        "model": "R_cal = alpha[source] * R_reported + beta[source] * I",
        "diagnostics": str(args.diagnostics.resolve()),
        "ground_truth": str(args.gt.resolve()),
        "timestamp_offset_sec": args.offset,
        "holdout_stride": None if args.time_blocks > 1 else args.holdout_stride,
        "time_blocks": args.time_blocks,
        "expected_coverage": {
            "q_le_1": 1.0 - math.exp(-0.5 * CHI2_Q1),
            "q_le_4": 1.0 - math.exp(-0.5 * CHI2_Q2),
            "q_le_9_21": 1.0 - math.exp(-0.5 * CHI2_Q99),
        },
        "groups": {},
    }
    tsv_rows = []
    for source in sources:
        source_rows = [row for row in rows if row["source"] == source]
        if args.time_blocks > 1:
            calibration_rows, holdout_rows = source_rows, []
        else:
            calibration_rows, holdout_rows = split_rows(source_rows, args.holdout_stride)
        alpha, beta, fitted = fit_calibration(calibration_rows)
        group = {
            "source": source,
            "total": len(source_rows),
            "calibration_count": len(calibration_rows),
            "holdout_count": len(holdout_rows),
            "fit_success": fitted,
            "alpha": alpha,
            "beta_m2": beta,
            "calibration": metrics(calibration_rows, alpha, beta),
            "holdout": metrics(holdout_rows, alpha, beta),
            "all_with_calibration": metrics(source_rows, alpha, beta),
            "accepted_with_calibration": metrics(
                [row for row in source_rows if row["accepted"]], alpha, beta
            ),
            "rejected_with_calibration": metrics(
                [row for row in source_rows if not row["accepted"]], alpha, beta
            ),
        }
        if args.time_blocks > 1:
            group["time_block_cv"] = time_block_cross_validation(
                source_rows, args.time_blocks
            )
        report["groups"][source] = group
        for subset_name in (
            "calibration",
            "holdout",
            "all_with_calibration",
            "accepted_with_calibration",
            "rejected_with_calibration",
        ):
            subset = group[subset_name]
            tsv_rows.append(
                {
                    "source": source,
                    "subset": subset_name,
                    "count": subset.get("count", 0),
                    "alpha": alpha,
                    "beta_m2": beta,
                    "rmse_m": subset.get("rmse_m", float("nan")),
                    "median_error_m": subset.get("median_error_m", float("nan")),
                    "p95_error_m": subset.get("p95_error_m", float("nan")),
                    "mean_mahalanobis2": subset.get("mean_mahalanobis2", float("nan")),
                    "median_mahalanobis2": subset.get("median_mahalanobis2", float("nan")),
                    "p95_mahalanobis2": subset.get("p95_mahalanobis2", float("nan")),
                    "coverage_q1": subset.get("coverage_q1", float("nan")),
                    "coverage_q4": subset.get("coverage_q4", float("nan")),
                    "coverage_q99": subset.get("coverage_q99", float("nan")),
                    "mean_nll": subset.get("mean_nll", float("nan")),
                }
            )
        if args.time_blocks > 1:
            for fold in group["time_block_cv"]["folds"]:
                subset = fold["holdout"]
                tsv_rows.append(
                    {
                        "source": source,
                        "subset": "time_block_{}".format(fold["block_index"]),
                        "count": subset.get("count", 0),
                        "alpha": fold["alpha"],
                        "beta_m2": fold["beta_m2"],
                        "rmse_m": subset.get("rmse_m", float("nan")),
                        "median_error_m": subset.get("median_error_m", float("nan")),
                        "p95_error_m": subset.get("p95_error_m", float("nan")),
                        "mean_mahalanobis2": subset.get("mean_mahalanobis2", float("nan")),
                        "median_mahalanobis2": subset.get("median_mahalanobis2", float("nan")),
                        "p95_mahalanobis2": subset.get("p95_mahalanobis2", float("nan")),
                        "coverage_q1": subset.get("coverage_q1", float("nan")),
                        "coverage_q4": subset.get("coverage_q4", float("nan")),
                        "coverage_q99": subset.get("coverage_q99", float("nan")),
                        "mean_nll": subset.get("mean_nll", float("nan")),
                    }
                )

    output_json = args.output_json or args.diagnostics.with_name(
        "covariance_calibration.json"
    )
    output_tsv = args.output_tsv or args.diagnostics.with_name(
        "covariance_calibration.tsv"
    )
    output_json.parent.mkdir(parents=True, exist_ok=True)
    output_tsv.parent.mkdir(parents=True, exist_ok=True)
    output_json.write_text(
        json.dumps(json_safe(report), indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    fields = list(tsv_rows[0].keys())
    with output_tsv.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, delimiter="\t")
        writer.writeheader()
        writer.writerows(tsv_rows)

    print("Calibration input rows: {}".format(len(rows)))
    print("Output JSON: {}".format(output_json))
    print("Output TSV : {}".format(output_tsv))
    for source in sources:
        group = report["groups"][source]
        if args.time_blocks > 1:
            cv = group["time_block_cv"]
            print(
                "{}: n={} full-fit alpha={:.6f} beta={:.6f} m^2; "
                "time-block alpha range=[{:.6f}, {:.6f}], "
                "beta range=[{:.6f}, {:.6f}] m^2".format(
                    source,
                    group["total"],
                    group["alpha"],
                    group["beta_m2"],
                    cv["alpha_min"],
                    cv["alpha_max"],
                    cv["beta_m2_min"],
                    cv["beta_m2_max"],
                )
            )
        else:
            holdout = group["holdout"]
            print(
                "{}: n={} alpha={:.6f} beta={:.6f} m^2; "
                "holdout={} RMSE={:.3f}m q95={:.3f} cov(q<=1)={:.3f} cov(q<=4)={:.3f}".format(
                    source,
                    group["total"],
                    group["alpha"],
                    group["beta_m2"],
                    group["holdout_count"],
                    holdout.get("rmse_m", float("nan")),
                    holdout.get("p95_mahalanobis2", float("nan")),
                    holdout.get("coverage_q1", float("nan")),
                    holdout.get("coverage_q4", float("nan")),
                )
            )


if __name__ == "__main__":
    main()
