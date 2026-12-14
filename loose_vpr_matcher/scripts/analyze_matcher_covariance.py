#!/usr/bin/env python3
"""Audit Matcher pixel-to-ENU uncertainty propagation against ground truth.

This is deliberately an offline diagnostic.  It reads the per-candidate TSV
written by ``LooseVprMatcher`` and compares the reported geodetic candidate
with GT at the query timestamp.  The propagated model is

    R_enu = J_map (P_H + s_pixel^2 I) J_map.T
            + map_registration_sigma^2 I

where ``P_H`` is the Homography-parameter contribution in satellite-pixel^2,
``J_map`` is the satellite-pixel-to-ENU Jacobian, and ``s_pixel`` is derived
from the inlier reprojection RMSE.  The default ``rmse2`` mode mirrors the
current conservative C++ implementation (RMSE^2 on each pixel axis); the
``rmse2_over_2`` mode treats RMSE as the norm of a 2-D isotropic residual.

The tool does not fit parameters and never edits a runtime configuration.  A
single Gaussian covariance is not expected to explain wrong retrieval tiles;
therefore results are reported separately for ``global`` and ``prediction``
and for GT-correct/uncertain/incorrect candidates.
"""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np


SOURCE_NAMES = {0: "unknown", 1: "global", 2: "prediction"}
CHI2_Q1 = 1.0
CHI2_Q4 = 4.0
CHI2_Q99 = 9.210340371976184


# Candidate fields used for the correct-vs-incorrect discrimination report.
# The list intentionally includes both raw geometry and derived Jacobian /
# uncertainty terms so the offline report can show which signals generalize
# across retrieval sources instead of selecting a threshold in C++ blindly.
DISCRIMINATION_METRICS = (
    "raw_matches",
    "inliers",
    "inlier_ratio",
    "reprojection_rmse_px",
    "reprojection_mean_px",
    "reprojection_median_px",
    "reprojection_p95_px",
    "reprojection_max_px",
    "inlier_coverage",
    "principal_hull_signed_distance_px",
    "principal_nearest_inlier_distance_px",
    "principal_local_inlier_count",
    "principal_support_sigma_m",
    "retrieval_score",
    "retrieval_margin",
    "selected_cluster_size",
    "selected_cluster_spread_m",
    "nearest_competing_cluster_distance_m",
    "homography_jacobian_frobenius",
    "pixel_to_enu_jacobian_frobenius",
    "query_to_enu_jacobian_frobenius",
    "jacobian_chain_error",
    "sigma_m",
    "sigma_minor_m",
    "selected_clustered_sigma_m",
    "predicted_sigma_major_m",
)

# Binary flags are reported separately from AUC because their useful
# direction is a discrete value (for example, hull membership 0/1).
BINARY_DISCRIMINATION_METRICS = (
    "principal_inside_inlier_hull",
    "principal_support_strong",
    "projection_covariance_valid",
    "covariance_fallback_used",
)


def finite(value):
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def integer(row, name, default=0):
    value = finite(row.get(name))
    return int(value) if value is not None else default


def ecef_to_enu_rotation(origin):
    x, y, z = origin
    longitude = math.atan2(y, x)
    horizontal = math.hypot(x, y)
    a = 6378137.0
    e2 = 6.6943799901413165e-3
    latitude = math.atan2(z, horizontal * (1.0 - e2))
    for _ in range(12):
        sin_lat = math.sin(latitude)
        n = a / math.sqrt(1.0 - e2 * sin_lat * sin_lat)
        altitude = horizontal / max(1.0e-12, math.cos(latitude)) - n
        latitude = math.atan2(
            z,
            horizontal * (1.0 - e2 * n / max(1.0, n + altitude)),
        )
    sin_lat = math.sin(latitude)
    cos_lat = math.cos(latitude)
    sin_lon = math.sin(longitude)
    cos_lon = math.cos(longitude)
    rotation = np.asarray(
        [
            [-sin_lon, cos_lon, 0.0],
            [-sin_lat * cos_lon, -sin_lat * sin_lon, cos_lat],
            [cos_lat * cos_lon, cos_lat * sin_lon, sin_lat],
        ],
        dtype=np.float64,
    )
    return rotation, latitude, longitude


def geodetic_to_ecef(longitude_deg, latitude_deg):
    longitude = math.radians(longitude_deg)
    latitude = math.radians(latitude_deg)
    a = 6378137.0
    e2 = 6.6943799901413165e-3
    sin_lat = math.sin(latitude)
    cos_lat = math.cos(latitude)
    n = a / math.sqrt(1.0 - e2 * sin_lat * sin_lat)
    return np.asarray(
        [
            n * cos_lat * math.cos(longitude),
            n * cos_lat * math.sin(longitude),
            n * (1.0 - e2) * sin_lat,
        ],
        dtype=np.float64,
    )


def load_ground_truth(path, origin_lon=None, origin_lat=None):
    timestamps = []
    positions = []
    with Path(path).open("r", encoding="utf-8") as stream:
        for line_number, line in enumerate(stream, 1):
            values = line.strip().split()
            if not values or values[0].startswith("#"):
                continue
            if len(values) < 4:
                raise ValueError("{}:{} has fewer than four columns".format(path, line_number))
            try:
                timestamps.append(float(values[0]))
                positions.append([float(values[1]), float(values[2]), float(values[3])])
            except ValueError as exception:
                raise ValueError("{}:{} is not numeric".format(path, line_number)) from exception
    if not timestamps:
        raise ValueError("ground truth is empty: {}".format(path))
    timestamps = np.asarray(timestamps, dtype=np.float64)
    positions = np.asarray(positions, dtype=np.float64)
    order = np.argsort(timestamps, kind="stable")
    timestamps = timestamps[order]
    positions = positions[order]
    keep = np.ones(timestamps.size, dtype=bool)
    keep[:-1] = timestamps[:-1] != timestamps[1:]
    timestamps = timestamps[keep]
    positions = positions[keep]

    # Zhouzhi GT files are ECEF.  A small-norm input is accepted as an already
    # converted ENU trajectory when an explicit geodetic origin is supplied.
    if np.median(np.linalg.norm(positions, axis=1)) > 1.0e6:
        origin_ecef = positions[0].copy()
        rotation, _, _ = ecef_to_enu_rotation(origin_ecef)
        enu = (rotation @ (positions - origin_ecef).T).T
    else:
        if origin_lon is None or origin_lat is None:
            raise ValueError(
                "GT is not ECEF; pass --origin-lon and --origin-lat to map candidate WGS84"
            )
        origin_ecef = geodetic_to_ecef(origin_lon, origin_lat)
        rotation, _, _ = ecef_to_enu_rotation(origin_ecef)
        enu = positions
    return timestamps, enu[:, :2], origin_ecef, rotation


def interpolate_xy(timestamp, gt_timestamps, gt_xy):
    if timestamp < gt_timestamps[0] or timestamp > gt_timestamps[-1]:
        return None
    return np.asarray(
        [
            np.interp(timestamp, gt_timestamps, gt_xy[:, 0]),
            np.interp(timestamp, gt_timestamps, gt_xy[:, 1]),
        ],
        dtype=np.float64,
    )


def matrix_from_row(row, prefix, names):
    values = [finite(row.get(prefix + name)) for name in names]
    if any(value is None for value in values):
        return None
    matrix = np.asarray([[values[0], values[1]], [values[2], values[3]]], dtype=np.float64)
    return matrix if np.all(np.isfinite(matrix)) else None


def covariance_from_row(row, map_registration_sigma_m, residual_mode):
    if "projection_covariance_valid" in row and integer(
            row, "projection_covariance_valid", 0) == 0:
        return None, "projection_covariance_unavailable"
    projection = matrix_from_row(
        row,
        "projection_covariance_px_",
        ("ee_m2", "en_m2", "ne_m2", "nn_m2"),
    )
    # The TSV stores the symmetric projection covariance as EE/EN/NN only in
    # current Matcher builds. Accept both the complete and compact spellings.
    if projection is None:
        ee = finite(row.get("projection_covariance_px_ee_m2"))
        en = finite(row.get("projection_covariance_px_en_m2"))
        nn = finite(row.get("projection_covariance_px_nn_m2"))
        if ee is None or en is None or nn is None:
            return None, "missing_projection_covariance"
        projection = np.asarray([[ee, en], [en, nn]], dtype=np.float64)
    jacobian = matrix_from_row(
        row,
        "pixel_to_enu_jacobian_",
        ("ee_m_per_px", "en_m_per_px", "ne_m_per_px", "nn_m_per_px"),
    )
    if jacobian is None:
        return None, "missing_pixel_to_enu_jacobian"
    rmse = finite(row.get("reprojection_rmse_px"))
    if rmse is None:
        return None, "missing_reprojection_rmse"
    residual_variance = rmse * rmse
    if residual_mode == "rmse2_over_2":
        residual_variance *= 0.5
    pixel_covariance = projection + residual_variance * np.eye(2)
    covariance = jacobian @ pixel_covariance @ jacobian.T
    covariance += map_registration_sigma_m * map_registration_sigma_m * np.eye(2)
    covariance = 0.5 * (covariance + covariance.T)
    if not np.all(np.isfinite(covariance)):
        return None, "nonfinite_propagated_covariance"
    eigenvalues = np.linalg.eigvalsh(covariance)
    if eigenvalues[0] <= 0.0:
        return None, "nonpositive_propagated_covariance"
    return covariance, "propagated"


def candidate_position(row, origin_ecef, ecef_to_enu):
    longitude = finite(row.get("longitude_deg"))
    latitude = finite(row.get("latitude_deg"))
    if longitude is None or latitude is None:
        return None
    if not (-180.0 <= longitude <= 180.0 and -90.0 <= latitude <= 90.0):
        return None
    delta = geodetic_to_ecef(longitude, latitude) - origin_ecef
    return (ecef_to_enu @ delta)[:2]


def load_candidates(path, gt_timestamps, gt_xy, origin_ecef, ecef_to_enu,
                    offset_sec, selected_only):
    with Path(path).open("r", encoding="utf-8") as stream:
        first = stream.readline()
        if not first:
            raise ValueError("candidate diagnostics is empty: {}".format(path))
        header = first.lstrip("# ").rstrip("\n").split("\t")
        rows = []
        for raw in csv.DictReader(stream, fieldnames=header, delimiter="\t"):
            if selected_only and integer(raw, "selected") == 0:
                continue
            if integer(raw, "status") != 1:
                continue
            timestamp = finite(raw.get("timestamp"))
            if timestamp is None:
                continue
            truth = interpolate_xy(timestamp + offset_sec, gt_timestamps, gt_xy)
            position = candidate_position(raw, origin_ecef, ecef_to_enu)
            if truth is None or position is None:
                continue
            error = position - truth
            row = dict(raw)
            row["timestamp_value"] = timestamp
            row["query_id_value"] = integer(raw, "query_id")
            row["source_name"] = SOURCE_NAMES.get(integer(raw, "source"), "unknown")
            row["position_en"] = position
            row["truth_en"] = truth
            row["error_en"] = error
            row["error_m"] = float(np.linalg.norm(error))
            homography_jacobian = matrix_from_row(
                raw, "homography_jacobian_",
                ("00_px_per_px", "01_px_per_px", "10_px_per_px", "11_px_per_px"))
            pixel_to_enu_jacobian = matrix_from_row(
                raw, "pixel_to_enu_jacobian_",
                ("ee_m_per_px", "en_m_per_px", "ne_m_per_px", "nn_m_per_px"))
            query_to_enu_jacobian = matrix_from_row(
                raw, "query_to_enu_jacobian_",
                ("ee_m_per_px", "en_m_per_px", "ne_m_per_px", "nn_m_per_px"))
            row["homography_jacobian_frobenius"] = (
                float(np.linalg.norm(homography_jacobian))
                if homography_jacobian is not None else None)
            row["pixel_to_enu_jacobian_frobenius"] = (
                float(np.linalg.norm(pixel_to_enu_jacobian))
                if pixel_to_enu_jacobian is not None else None)
            row["query_to_enu_jacobian_frobenius"] = (
                float(np.linalg.norm(query_to_enu_jacobian))
                if query_to_enu_jacobian is not None else None)
            if (homography_jacobian is not None and
                    pixel_to_enu_jacobian is not None and
                    query_to_enu_jacobian is not None):
                row["jacobian_chain_error"] = float(np.linalg.norm(
                    query_to_enu_jacobian -
                    pixel_to_enu_jacobian @ homography_jacobian))
            else:
                row["jacobian_chain_error"] = None
            row["propagated_covariance"], row["covariance_reason"] = None, "not_computed"
            rows.append(row)
    return rows


def covariance_metrics(rows, map_registration_sigma_m, residual_mode,
                       correct_error_max_m, incorrect_error_min_m):
    all_errors = np.asarray([row["error_m"] for row in rows], dtype=np.float64)
    errors = []
    nis = []
    sigmas = []
    propagated = 0
    fallback_reasons = {}
    for row in rows:
        covariance, reason = covariance_from_row(
            row, map_registration_sigma_m, residual_mode)
        row["propagated_covariance"] = covariance
        row["covariance_reason"] = reason
        row["predicted_sigma_major_m"] = None
        if covariance is None:
            fallback_reasons[reason] = fallback_reasons.get(reason, 0) + 1
            continue
        propagated += 1
        try:
            nis_value = float(row["error_en"] @ np.linalg.solve(covariance, row["error_en"]))
            eig = np.linalg.eigvalsh(covariance)
            sigma = math.sqrt(float(eig[-1]))
        except (np.linalg.LinAlgError, FloatingPointError):
            fallback_reasons["solve_failed"] = fallback_reasons.get("solve_failed", 0) + 1
            continue
        if math.isfinite(nis_value) and math.isfinite(sigma):
            row["predicted_sigma_major_m"] = sigma
            errors.append(row["error_m"])
            nis.append(nis_value)
            sigmas.append(sigma)
    result = {
        "count": len(rows),
        "propagated_count": propagated,
        "propagated_fraction": float(propagated) / len(rows) if rows else 0.0,
        "covariance_fallback_reasons": fallback_reasons,
        "correct_count": int(np.sum(all_errors <= correct_error_max_m)),
        "uncertain_count": int(np.sum(
            (all_errors > correct_error_max_m) &
            (all_errors <= incorrect_error_min_m))),
        "incorrect_count": int(np.sum(all_errors > incorrect_error_min_m)),
    }
    if not nis:
        return result
    errors = np.asarray(errors, dtype=np.float64)
    nis = np.asarray(nis, dtype=np.float64)
    sigmas = np.asarray(sigmas, dtype=np.float64)
    result.update({
        "error_rmse_m": float(math.sqrt(np.mean(errors * errors))),
        "error_median_m": float(np.median(errors)),
        "error_p90_m": float(np.quantile(errors, 0.90)),
        "error_p95_m": float(np.quantile(errors, 0.95)),
        "predicted_sigma_major_median": float(np.median(sigmas)),
        "nis_mean": float(np.mean(nis)),
        "nis_median": float(np.median(nis)),
        "nis_p95": float(np.quantile(nis, 0.95)),
        "coverage_q1": float(np.mean(nis <= CHI2_Q1)),
        "coverage_q4": float(np.mean(nis <= CHI2_Q4)),
        "coverage_q99": float(np.mean(nis <= CHI2_Q99)),
        "expected_coverage_q1": 1.0 - math.exp(-0.5 * CHI2_Q1),
        "expected_coverage_q4": 1.0 - math.exp(-0.5 * CHI2_Q4),
        "expected_coverage_q99": 1.0 - math.exp(-0.5 * CHI2_Q99),
        "propagated_correct_count": int(np.sum(errors <= correct_error_max_m)),
        "propagated_uncertain_count": int(np.sum(
            (errors > correct_error_max_m) & (errors <= incorrect_error_min_m))),
        "propagated_incorrect_count": int(np.sum(errors > incorrect_error_min_m)),
    })
    return result


def _class_name(error_m, correct_error_max_m, incorrect_error_min_m):
    if error_m <= correct_error_max_m:
        return "correct"
    if error_m <= incorrect_error_min_m:
        return "uncertain"
    return "incorrect"


def _finite_metric_values(rows, field, class_name, correct_error_max_m,
                         incorrect_error_min_m):
    values = []
    for row in rows:
        if _class_name(row["error_m"], correct_error_max_m,
                       incorrect_error_min_m) != class_name:
            continue
        value = finite(row.get(field))
        if value is not None:
            values.append(value)
    return np.asarray(values, dtype=np.float64)


def _finite_binary_values(rows, field, class_name, correct_error_max_m,
                          incorrect_error_min_m):
    """Read only known 0/1 flags; -1 is the Matcher 'unknown' sentinel."""
    values = _finite_metric_values(
        rows, field, class_name, correct_error_max_m, incorrect_error_min_m)
    return values[np.logical_or(values == 0.0, values == 1.0)]


def _distribution(values):
    if values.size == 0:
        return {"count": 0}
    return {
        "count": int(values.size),
        "p10": float(np.quantile(values, 0.10)),
        "median": float(np.median(values)),
        "p90": float(np.quantile(values, 0.90)),
        "mean": float(np.mean(values)),
    }


def _auc_incorrect_higher(correct, incorrect):
    """Mann-Whitney AUC: probability an incorrect value ranks higher."""
    if correct.size == 0 or incorrect.size == 0:
        return None
    values = np.concatenate((correct, incorrect))
    order = np.argsort(values, kind="stable")
    ranks = np.empty(values.size, dtype=np.float64)
    sorted_values = values[order]
    start = 0
    while start < sorted_values.size:
        end = start + 1
        while end < sorted_values.size and sorted_values[end] == sorted_values[start]:
            end += 1
        ranks[order[start:end]] = 0.5 * (start + end - 1) + 1.0
        start = end
    incorrect_rank_sum = float(np.sum(ranks[correct.size:]))
    u = incorrect_rank_sum - incorrect.size * (incorrect.size + 1) * 0.5
    return float(u / (correct.size * incorrect.size))


def _best_threshold(correct, incorrect, higher_is_bad):
    """Return the threshold with the best balanced accuracy."""
    if correct.size == 0 or incorrect.size == 0:
        return None
    values = np.unique(np.concatenate((correct, incorrect)))
    best = None
    for threshold in values:
        if higher_is_bad:
            true_positive = int(np.sum(incorrect >= threshold))
            false_positive = int(np.sum(correct >= threshold))
        else:
            true_positive = int(np.sum(incorrect <= threshold))
            false_positive = int(np.sum(correct <= threshold))
        tpr = float(true_positive) / incorrect.size
        fpr = float(false_positive) / correct.size
        balanced_accuracy = 0.5 * (tpr + (1.0 - fpr))
        candidate = (balanced_accuracy, tpr, -fpr, float(threshold))
        if best is None or candidate > best[0]:
            best = (candidate, float(threshold), tpr, fpr, balanced_accuracy)
    _, threshold, tpr, fpr, balanced_accuracy = best
    return {
        "threshold": threshold,
        "balanced_accuracy": balanced_accuracy,
        "tpr": tpr,
        "fpr": fpr,
    }


def discrimination_metrics(rows, correct_error_max_m, incorrect_error_min_m):
    """Compare geometry signals for correct and incorrect candidates only."""
    class_counts = {"correct": 0, "uncertain": 0, "incorrect": 0}
    for row in rows:
        class_counts[_class_name(row["error_m"], correct_error_max_m,
                                  incorrect_error_min_m)] += 1
    result = {"class_counts": class_counts, "continuous": {}, "binary": {}}

    for field in DISCRIMINATION_METRICS:
        correct = _finite_metric_values(
            rows, field, "correct", correct_error_max_m, incorrect_error_min_m)
        incorrect = _finite_metric_values(
            rows, field, "incorrect", correct_error_max_m, incorrect_error_min_m)
        entry = {
            "correct": _distribution(correct),
            "incorrect": _distribution(incorrect),
            "auc_higher_is_bad": _auc_incorrect_higher(correct, incorrect),
            "auc_lower_is_bad": _auc_incorrect_higher(-correct, -incorrect)
            if correct.size and incorrect.size else None,
        }
        auc_candidates = []
        if entry["auc_higher_is_bad"] is not None:
            auc_candidates.append((entry["auc_higher_is_bad"], "higher_is_bad"))
        if entry["auc_lower_is_bad"] is not None:
            auc_candidates.append((entry["auc_lower_is_bad"], "lower_is_bad"))
        if auc_candidates:
            best_auc, direction = max(auc_candidates, key=lambda item: item[0])
            entry["best_auc"] = best_auc
            entry["best_direction"] = direction
            threshold = _best_threshold(correct, incorrect,
                                        direction == "higher_is_bad")
            if threshold is not None:
                entry.update({
                    "best_threshold": threshold["threshold"],
                    "best_balanced_accuracy": threshold["balanced_accuracy"],
                    "best_tpr": threshold["tpr"],
                    "best_fpr": threshold["fpr"],
                })
        else:
            entry.update({"best_auc": None, "best_direction": None})
        result["continuous"][field] = entry

    for field in BINARY_DISCRIMINATION_METRICS:
        correct = _finite_binary_values(
            rows, field, "correct", correct_error_max_m, incorrect_error_min_m)
        incorrect = _finite_binary_values(
            rows, field, "incorrect", correct_error_max_m, incorrect_error_min_m)
        entry = {
            "correct": _distribution(correct),
            "incorrect": _distribution(incorrect),
            "correct_fraction_one": (
                float(np.mean(correct == 1.0)) if correct.size else None),
            "incorrect_fraction_one": (
                float(np.mean(incorrect == 1.0)) if incorrect.size else None),
        }
        # Evaluate both binary rejection rules and retain the better one.
        rules = []
        for one_is_bad in (True, False):
            if not correct.size or not incorrect.size:
                continue
            if one_is_bad:
                tpr = float(np.sum(incorrect == 1.0)) / incorrect.size
                fpr = float(np.sum(correct == 1.0)) / correct.size
            else:
                tpr = float(np.sum(incorrect == 0.0)) / incorrect.size
                fpr = float(np.sum(correct == 0.0)) / correct.size
            rules.append((0.5 * (tpr + 1.0 - fpr), one_is_bad, tpr, fpr))
        if rules:
            balanced_accuracy, one_is_bad, tpr, fpr = max(rules, key=lambda item: item[0])
            entry.update({
                "best_rule": "one_is_bad" if one_is_bad else "zero_is_bad",
                "best_balanced_accuracy": balanced_accuracy,
                "best_tpr": tpr,
                "best_fpr": fpr,
            })
        result["binary"][field] = entry
    return result


def correlation(rows, field):
    values = []
    errors = []
    for row in rows:
        value = finite(row.get(field))
        if value is not None and math.isfinite(row["error_m"]):
            values.append(value)
            errors.append(row["error_m"])
    if len(values) < 2 or np.std(values) <= 1.0e-12 or np.std(errors) <= 1.0e-12:
        return None
    return float(np.corrcoef(np.asarray(values), np.asarray(errors))[0, 1])


def json_safe(value):
    if isinstance(value, dict):
        return {key: json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [json_safe(item) for item in value]
    if isinstance(value, np.ndarray):
        return [json_safe(item) for item in value.tolist()]
    if isinstance(value, (np.integer,)):
        return int(value)
    if isinstance(value, (np.floating,)):
        return float(value)
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--candidates", type=Path, required=True)
    parser.add_argument("--gt", type=Path, required=True)
    parser.add_argument("--output-json", type=Path, required=True)
    parser.add_argument("--output-tsv", type=Path)
    parser.add_argument("--offset", type=float, default=0.0,
                        help="seconds added to candidate timestamps before GT interpolation")
    parser.add_argument("--origin-lon", type=float)
    parser.add_argument("--origin-lat", type=float)
    parser.add_argument("--selected-only", action="store_true",
                        help="analyze only the candidate selected by Matcher")
    parser.add_argument("--map-registration-sigma-m", type=float, default=2.0)
    parser.add_argument("--residual-mode", choices=("rmse2", "rmse2_over_2"), default="rmse2")
    parser.add_argument("--correct-error-max-m", type=float, default=5.0)
    parser.add_argument("--incorrect-error-min-m", type=float, default=8.0)
    args = parser.parse_args()
    if args.origin_lon is not None and args.origin_lat is None:
        parser.error("--origin-lon and --origin-lat must be supplied together")
    if args.origin_lat is not None and args.origin_lon is None:
        parser.error("--origin-lon and --origin-lat must be supplied together")
    if args.map_registration_sigma_m < 0.0:
        parser.error("--map-registration-sigma-m must be non-negative")
    if args.incorrect_error_min_m <= args.correct_error_max_m:
        parser.error("incorrect error threshold must exceed correct error threshold")

    gt_timestamps, gt_xy, origin_ecef, ecef_to_enu = load_ground_truth(
        args.gt, args.origin_lon, args.origin_lat)
    rows = load_candidates(
        args.candidates, gt_timestamps, gt_xy, origin_ecef, ecef_to_enu,
        args.offset, args.selected_only)
    if not rows:
        raise ValueError("no valid candidate rows with GT support")

    groups = {"all": rows}
    for source in sorted(set(row["source_name"] for row in rows)):
        groups["source:" + source] = [row for row in rows if row["source_name"] == source]
    for rank in sorted(set(integer(row, "retrieval_rank", -1) for row in rows)):
        if rank > 0:
            groups["rank:" + str(rank)] = [
                row for row in rows if integer(row, "retrieval_rank", -1) == rank
            ]
    report = {
        "schema_version": 2,
        "diagnostics": str(args.candidates.resolve()),
        "ground_truth": str(args.gt.resolve()),
        "timestamp_offset_sec": args.offset,
        "selected_only": args.selected_only,
        "residual_mode": args.residual_mode,
        "map_registration_sigma_m": args.map_registration_sigma_m,
        "correct_error_max_m": args.correct_error_max_m,
        "incorrect_error_min_m": args.incorrect_error_min_m,
        "rows_loaded": len(rows),
        "groups": {},
    }
    for name, subset in groups.items():
        group = covariance_metrics(
            subset, args.map_registration_sigma_m, args.residual_mode,
            args.correct_error_max_m, args.incorrect_error_min_m)
        group["source"] = name
        group["discrimination"] = discrimination_metrics(
            subset, args.correct_error_max_m, args.incorrect_error_min_m)
        for field in (
            "reprojection_rmse_px", "reprojection_mean_px", "reprojection_median_px",
            "reprojection_p95_px", "reprojection_max_px", "inlier_ratio",
            "inlier_coverage", "retrieval_score", "retrieval_margin",
            "homography_jacobian_frobenius",
            "pixel_to_enu_jacobian_frobenius",
            "query_to_enu_jacobian_frobenius", "jacobian_chain_error",
        ):
            group["correlation_{}__error_m".format(field)] = correlation(subset, field)
        report["groups"][name] = group

    # Candidate-level rank recall: whether any tested rank is close to GT for
    # each query. This distinguishes "correct tile absent" from "correct tile
    # present but selected incorrectly" without changing online behavior.
    queries = {}
    for row in rows:
        queries.setdefault(row["query_id_value"], []).append(row)
    rank_recall = {}
    all_query_count = len(queries)
    for rank_limit in range(1, max(
            integer(row, "retrieval_rank", 1) for row in rows) + 1):
        per_query = []
        for candidates in queries.values():
            tested = [row for row in candidates
                      if 0 < integer(row, "retrieval_rank", -1) <= rank_limit]
            if tested:
                per_query.append(min(row["error_m"] for row in tested))
        if per_query:
            errors = np.asarray(per_query, dtype=np.float64)
            correct_query_count = int(np.sum(errors <= args.correct_error_max_m))
            rank_recall[str(rank_limit)] = {
                # ``available_query_count`` is the number of queries with at
                # least one candidate at or above this rank.  The all-query
                # denominator is reported separately because sparse TSVs
                # (especially --selected-only) do not contain every rank.
                "all_query_count": all_query_count,
                "available_query_count": int(errors.size),
                "correct_query_count": correct_query_count,
                "correct_fraction_all": float(correct_query_count) / all_query_count
                if all_query_count else 0.0,
                "correct_fraction_available": float(correct_query_count) / errors.size,
                "correct_query_fraction": float(correct_query_count) / errors.size,
                "median_best_error_m": float(np.median(errors)),
                "p95_best_error_m": float(np.quantile(errors, 0.95)),
            }
    report["rank_recall"] = rank_recall
    report["rank_recall_note"] = (
        "For a complete candidate TSV, correct_fraction_all is the fraction of "
        "queries whose best candidate up to rank K is correct. With --selected-only, "
        "rank is only the selected candidate rank and is not a Top-K recall curve."
    )

    args.output_json.parent.mkdir(parents=True, exist_ok=True)
    with args.output_json.open("w", encoding="utf-8") as stream:
        json.dump(json_safe(report), stream, indent=2, sort_keys=True)
        stream.write("\n")
    if args.output_tsv:
        args.output_tsv.parent.mkdir(parents=True, exist_ok=True)
        with args.output_tsv.open("w", encoding="utf-8", newline="") as stream:
            fieldnames = [
                "group", "count", "propagated_count", "error_rmse_m",
                "error_median_m", "error_p95_m", "nis_mean", "nis_p95",
                "coverage_q1", "coverage_q4", "coverage_q99",
                "correct_count", "uncertain_count", "incorrect_count",
            ]
            writer = csv.DictWriter(stream, fieldnames=fieldnames, delimiter="\t")
            writer.writeheader()
            for name, group in report["groups"].items():
                output_row = {field: group.get(field, "") for field in fieldnames}
                output_row["group"] = name
                writer.writerow(output_row)
    print("Loaded {} valid candidate rows from {}".format(len(rows), args.candidates))
    for name, group in report["groups"].items():
        print("{}: count={} propagated={} error_rmse={} nis_mean={} q99={}".format(
            name, group.get("count", 0), group.get("propagated_count", 0),
            group.get("error_rmse_m", "nan"), group.get("nis_mean", "nan"),
            group.get("coverage_q99", "nan")))
        classes = group.get("discrimination", {}).get("class_counts", {})
        print("  classes: correct={} uncertain={} incorrect={}".format(
            classes.get("correct", 0), classes.get("uncertain", 0),
            classes.get("incorrect", 0)))
        continuous = group.get("discrimination", {}).get("continuous", {})
        ranked = sorted(
            ((entry.get("best_auc"), field, entry.get("best_direction"),
              entry.get("best_threshold"), entry.get("best_balanced_accuracy"))
             for field, entry in continuous.items()
             if entry.get("best_auc") is not None),
            key=lambda item: item[0], reverse=True)
        for auc, field, direction, threshold, balanced_accuracy in ranked[:5]:
            print("  metric {}: auc={:.3f} direction={} threshold={} bal_acc={:.3f}".format(
                field, auc, direction, threshold, balanced_accuracy))
    print("Wrote {}".format(args.output_json))
    if args.output_tsv:
        print("Wrote {}".format(args.output_tsv))


if __name__ == "__main__":
    main()
