#!/usr/bin/env python3
"""Cross-dataset validation for the raw Matcher covariance model.

Each dataset argument is ``NAME DIAGNOSTICS GT OFFSET ESTIMATE``.  The tool
fits the existing ``R_cal = alpha * R_reported + beta * I`` model on one or
more datasets and evaluates it on a different dataset.  It is diagnostic
only; no Fusion configuration or runtime output is modified.

The input diagnostics must use covariance semantics version 2: the historical
``reported_*`` columns contain raw Matcher covariance in the Fusion ENU origin,
without Fusion-side minimum-noise floors or repeated-tile inflation.
"""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

from calibrate_fusion_covariance import (
    fit_calibration,
    load_ground_truth,
    load_measurements,
    metrics,
)


def parse_tum(path):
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
                timestamp = float(values[0])
                position = [float(values[1]), float(values[2]), float(values[3])]
            except ValueError as exception:
                raise ValueError("{}:{} is not numeric".format(path, line_number)) from exception
            timestamps.append(timestamp)
            positions.append(position)
    if not timestamps:
        raise ValueError("estimate is empty: {}".format(path))
    order = np.argsort(np.asarray(timestamps), kind="stable")
    return np.asarray(timestamps)[order], np.asarray(positions)[order]


def matcher_attempt_metrics(path):
    """Count all Matcher outcomes, including rows unusable for covariance."""
    with Path(path).open("r", encoding="utf-8") as stream:
        header = stream.readline().lstrip("# ").rstrip("\n").split("\t")
        rows = list(csv.DictReader(stream, fieldnames=header, delimiter="\t"))
    result = {}
    for row in rows:
        source = row.get("source", "unknown") or "unknown"
        try:
            status = int(row.get("matcher_status", 0))
        except (TypeError, ValueError):
            status = 0
        group = result.setdefault(source, {
            "total": 0,
            "status_counts": {},
            "valid_count": 0,
            "no_geometric_match_count": 0,
            "low_geometric_quality_count": 0,
        })
        group["total"] += 1
        key = str(status)
        group["status_counts"][key] = group["status_counts"].get(key, 0) + 1
        if status == 1:
            group["valid_count"] += 1
        elif status == 3:
            group["no_geometric_match_count"] += 1
        elif status == 4:
            group["low_geometric_quality_count"] += 1
    for group in result.values():
        group["valid_rate"] = (
            float(group["valid_count"]) / group["total"] if group["total"] else 0.0
        )
    return result


def geometry_quality(row, args):
    """Check the same basic geometric fields used by Matcher acceptance."""
    return (
        row["raw_match_count"] >= args.min_raw_matches and
        row["inlier_count"] >= args.min_inliers and
        row["inlier_ratio"] is not None and
        row["inlier_ratio"] >= args.min_inlier_ratio and
        row["reprojection_rmse_px"] is not None and
        row["reprojection_rmse_px"] <= args.max_reprojection_rmse_px and
        row["inlier_coverage"] is not None and
        row["inlier_coverage"] >= args.min_inlier_coverage
    )


def classify_rows(rows, args):
    """Return geometry-qualified, GT-correct, uncertain, and incorrect rows."""
    quality = [row for row in rows if geometry_quality(row, args)]
    correct = [row for row in quality if np.linalg.norm(row["error"]) <= args.correct_error_max_m]
    uncertain = [
        row for row in quality
        if args.correct_error_max_m < np.linalg.norm(row["error"]) <= args.incorrect_error_min_m
    ]
    incorrect = [row for row in quality if np.linalg.norm(row["error"]) > args.incorrect_error_min_m]
    return quality, correct, uncertain, incorrect


def measurement_error_metrics(rows, correct_error_max_m, incorrect_error_min_m):
    accepted = [row for row in rows if row["accepted"]]
    rejected = [row for row in rows if not row["accepted"]]
    errors = np.asarray([np.linalg.norm(row["error"]) for row in rows], dtype=np.float64)
    bad = errors > incorrect_error_min_m
    accepted_bad = sum(row["accepted"] and np.linalg.norm(row["error"]) > incorrect_error_min_m
                       for row in rows)
    rejected_good = sum((not row["accepted"]) and
                        np.linalg.norm(row["error"]) <= correct_error_max_m
                        for row in rows)
    return {
        "correct_error_max_m": correct_error_max_m,
        "incorrect_error_min_m": incorrect_error_min_m,
        "accepted_count": len(accepted),
        "rejected_count": len(rejected),
        "bad_measurement_count": int(np.sum(bad)),
        "false_accept_count": int(accepted_bad),
        "false_accept_rate_among_accepted": (
            float(accepted_bad) / len(accepted) if accepted else None
        ),
        "false_accept_rate_all_valid": (
            float(accepted_bad) / len(rows) if rows else None
        ),
        "false_reject_count": int(rejected_good),
        "false_reject_rate_among_rejected": (
            float(rejected_good) / len(rejected) if rejected else None
        ),
        "correct_count": int(np.sum(errors <= correct_error_max_m)),
        "uncertain_count": int(np.sum(
            (errors > correct_error_max_m) & (errors <= incorrect_error_min_m)
        )),
        "incorrect_count": int(np.sum(errors > incorrect_error_min_m)),
    }


def recovery_audit(diagnostics_path, estimate_path, gt_timestamps, gt_positions,
                   error_increase_threshold_m):
    """Audit recovery-like events without claiming causal false-recovery labels.

    ``recovery_required`` is a health state, not a commit event.  We therefore
    report candidate event counts and the before/after GT error change, while
    explicitly keeping the result diagnostic.
    """
    with Path(diagnostics_path).open("r", encoding="utf-8") as stream:
        header = stream.readline().lstrip("# ").rstrip("\n").split("\t")
        rows = list(csv.DictReader(stream, fieldnames=header, delimiter="\t"))
    estimate_t, estimate_xyz = parse_tum(estimate_path)
    estimate_xy = estimate_xyz[:, :2]
    gt_xy = np.column_stack((gt_positions[:, 0], gt_positions[:, 1]))

    def error_at(timestamp):
        if timestamp < estimate_t[0] or timestamp > estimate_t[-1]:
            return None
        estimate = np.asarray([
            np.interp(timestamp, estimate_t, estimate_xy[:, 0]),
            np.interp(timestamp, estimate_t, estimate_xy[:, 1]),
        ])
        truth = np.asarray([
            np.interp(timestamp, gt_timestamps, gt_xy[:, 0]),
            np.interp(timestamp, gt_timestamps, gt_xy[:, 1]),
        ])
        return float(np.linalg.norm(estimate - truth))

    events = []
    previous_recovery_required = False
    for row in rows:
        try:
            timestamp = float(row["timestamp"])
            recovery_required = int(row.get("recovery_required", 0)) != 0
        except (KeyError, TypeError, ValueError):
            continue
        detail = row.get("detail", "")
        explicit = any(token in detail.lower() for token in (
            "global bootstrap initialized",
            "global recovery committed",
            "rolled back tracking scale",
        ))
        rising_health = recovery_required and not previous_recovery_required
        previous_recovery_required = recovery_required
        if not explicit and not rising_health:
            continue
        before = error_at(timestamp - 1.0)
        after = error_at(timestamp + 1.0)
        delta = after - before if before is not None and after is not None else None
        events.append({
            "timestamp": timestamp,
            "query_id": int(row.get("query_id", 0)),
            "kind": "explicit" if explicit else "health_transition",
            "detail": detail,
            "error_before_m": before,
            "error_after_m": after,
            "error_increase_m": delta,
            "suspect_false_recovery": (
                delta is not None and delta > error_increase_threshold_m
            ),
        })
    return {
        "event_count": len(events),
        "suspect_false_recovery_count": sum(
            event["suspect_false_recovery"] for event in events
        ),
        "error_increase_threshold_m": error_increase_threshold_m,
        "events": events,
        "interpretation": (
            "Candidate labels compare public trajectory error one second before "
            "and after an event; they are diagnostic and are not causal proof."
        ),
    }


def fit_by_source(rows):
    result = {}
    for source in sorted(set(row["source"] for row in rows)):
        source_rows = [row for row in rows if row["source"] == source]
        alpha, beta, fitted = fit_calibration(source_rows)
        result[source] = {
            "alpha": alpha,
            "beta_m2": beta,
            "fit_success": fitted,
            "count": len(source_rows),
        }
    return result


def evaluate_by_source(rows, parameters):
    result = {}
    for source, parameter in parameters.items():
        source_rows = [row for row in rows if row["source"] == source]
        result[source] = {
            "parameters": parameter,
            "metrics": metrics(source_rows, parameter["alpha"], parameter["beta_m2"]),
        }
    return result


def dataset_spec(values):
    name, diagnostics, ground_truth, offset, estimate = values
    gt_timestamps, gt_positions = load_ground_truth(Path(ground_truth))
    rows = load_measurements(Path(diagnostics), gt_timestamps, gt_positions, float(offset))
    return {
        "name": name,
        "diagnostics": diagnostics,
        "ground_truth": ground_truth,
        "offset_sec": float(offset),
        "estimate": estimate,
        "rows": rows,
        "gt_timestamps": gt_timestamps,
        "gt_positions": gt_positions,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--dataset", action="append", nargs=5, required=True,
        metavar=("NAME", "DIAGNOSTICS", "GT", "OFFSET", "ESTIMATE"),
        help="dataset specification; repeat at least twice",
    )
    parser.add_argument("--output-json", required=True)
    parser.add_argument("--output-tsv", required=True)
    parser.add_argument("--correct-error-max-m", type=float, default=5.0)
    parser.add_argument("--incorrect-error-min-m", type=float, default=8.0)
    parser.add_argument("--min-raw-matches", type=int, default=12)
    parser.add_argument("--min-inliers", type=int, default=12)
    parser.add_argument("--min-inlier-ratio", type=float, default=0.25)
    parser.add_argument("--max-reprojection-rmse-px", type=float, default=8.0)
    parser.add_argument("--min-inlier-coverage", type=float, default=0.02)
    parser.add_argument("--recovery-error-increase-threshold-m", type=float, default=2.0)
    args = parser.parse_args()
    if len(args.dataset) < 2:
        parser.error("at least two --dataset specifications are required")
    if args.incorrect_error_min_m <= args.correct_error_max_m:
        parser.error("incorrect error threshold must exceed correct error threshold")

    datasets = [dataset_spec(values) for values in args.dataset]
    all_rows = [row for dataset in datasets for row in dataset["rows"]]
    report = {
        "schema_version": 1,
        "model": "R_cal = alpha[source] * R_matcher + beta[source] * I",
        "correct_error_max_m": args.correct_error_max_m,
        "incorrect_error_min_m": args.incorrect_error_min_m,
        "geometry_thresholds": {
            "min_raw_matches": args.min_raw_matches,
            "min_inliers": args.min_inliers,
            "min_inlier_ratio": args.min_inlier_ratio,
            "max_reprojection_rmse_px": args.max_reprojection_rmse_px,
            "min_inlier_coverage": args.min_inlier_coverage,
        },
        "recovery_error_increase_threshold_m": args.recovery_error_increase_threshold_m,
        "datasets": {},
        "experiments": {},
    }

    for dataset in datasets:
        name = dataset["name"]
        rows = dataset["rows"]
        quality_rows, correct_rows, uncertain_rows, incorrect_rows = classify_rows(rows, args)
        report["datasets"][name] = {
            "diagnostics": dataset["diagnostics"],
            "ground_truth": dataset["ground_truth"],
            "offset_sec": dataset["offset_sec"],
            "count": len(rows),
            "quality_count": len(quality_rows),
            "quality_rejected_count": len(rows) - len(quality_rows),
            "correct_count": len(correct_rows),
            "uncertain_count": len(uncertain_rows),
            "incorrect_count": len(incorrect_rows),
            "by_source": {},
            "matcher_attempts": matcher_attempt_metrics(dataset["diagnostics"]),
            "acceptance": measurement_error_metrics(
                rows, args.correct_error_max_m, args.incorrect_error_min_m
            ),
            "recovery_audit": recovery_audit(
                dataset["diagnostics"], dataset["estimate"],
                dataset["gt_timestamps"], dataset["gt_positions"],
                args.recovery_error_increase_threshold_m,
            ),
        }
        # Fit nominal covariance only on geometry-qualified and GT-confirmed
        # correct rows. All rows remain in the risk statistics above.
        fitted = fit_by_source(correct_rows)
        evaluated = evaluate_by_source(rows, fitted)
        for source in fitted:
            source_rows = [row for row in rows if row["source"] == source]
            source_quality = [row for row in quality_rows if row["source"] == source]
            source_correct = [row for row in correct_rows if row["source"] == source]
            source_uncertain = [row for row in uncertain_rows if row["source"] == source]
            source_incorrect = [row for row in incorrect_rows if row["source"] == source]
            report["datasets"][name]["by_source"][source] = {
                "fit": fitted[source],
                "fit_population": "geometry-qualified and GT-confirmed correct",
                "quality_count": len(source_quality),
                "quality_rejected_count": len(source_rows) - len(source_quality),
                "correct_count": len(source_correct),
                "uncertain_count": len(source_uncertain),
                "incorrect_count": len(source_incorrect),
                "metrics": evaluated[source]["metrics"],
                "correct_metrics": metrics(
                    source_correct, fitted[source]["alpha"], fitted[source]["beta_m2"]
                ),
                "uncertain_metrics": metrics(
                    source_uncertain, fitted[source]["alpha"], fitted[source]["beta_m2"]
                ),
                "incorrect_metrics": metrics(
                    source_incorrect, fitted[source]["alpha"], fitted[source]["beta_m2"]
                ),
            }

    _, pooled_correct, _, _ = classify_rows(all_rows, args)
    pooled_parameters = fit_by_source(pooled_correct)
    report["experiments"]["pooled_fit"] = {
        "train_datasets": [dataset["name"] for dataset in datasets],
        "parameters": pooled_parameters,
        "evaluation": {
            dataset["name"]: evaluate_by_source(dataset["rows"], pooled_parameters)
            for dataset in datasets
        },
        "nominal_evaluation": {
            dataset["name"]: evaluate_by_source(
                classify_rows(dataset["rows"], args)[1], pooled_parameters
            )
            for dataset in datasets
        },
    }

    lodo = {}
    for held_out in datasets:
        train_rows = [
            row for dataset in datasets if dataset is not held_out
            for row in dataset["rows"]
        ]
        _, train_correct, _, _ = classify_rows(train_rows, args)
        parameters = fit_by_source(train_correct)
        lodo[held_out["name"]] = {
            "train_datasets": [
                dataset["name"] for dataset in datasets if dataset is not held_out
            ],
            "parameters": parameters,
            "evaluation": evaluate_by_source(held_out["rows"], parameters),
            "nominal_evaluation": evaluate_by_source(
                classify_rows(held_out["rows"], args)[1], parameters
            ),
        }
    report["experiments"]["leave_one_dataset_out"] = lodo

    output_json = Path(args.output_json)
    output_tsv = Path(args.output_tsv)
    output_json.parent.mkdir(parents=True, exist_ok=True)
    output_tsv.parent.mkdir(parents=True, exist_ok=True)
    with output_json.open("w", encoding="utf-8") as stream:
        json.dump(report, stream, indent=2, sort_keys=True)
        stream.write("\n")
    with output_tsv.open("w", encoding="utf-8", newline="") as stream:
        fields = [
            "experiment", "subset", "train_datasets", "test_dataset", "source", "count",
            "alpha", "beta_m2", "rmse_m", "mean_mahalanobis2", "p95_mahalanobis2",
            "coverage_q1", "coverage_q4", "coverage_q99", "mean_nll",
        ]
        writer = csv.DictWriter(stream, fieldnames=fields, delimiter="\t")
        writer.writeheader()
        for name, dataset in report["datasets"].items():
            for source, values in dataset["by_source"].items():
                for subset_name, metrics_name in (
                    ("all", "metrics"),
                    ("correct", "correct_metrics"),
                    ("uncertain", "uncertain_metrics"),
                    ("incorrect", "incorrect_metrics"),
                ):
                    row = values["fit"].copy()
                    row.update(values[metrics_name])
                    writer.writerow({
                        "experiment": "within_dataset_fit",
                        "subset": subset_name,
                        "train_datasets": name,
                        "test_dataset": name,
                        "source": source,
                        **{field: row.get(field, "") for field in fields[5:]},
                    })
        for experiment_name in ("pooled_fit", "leave_one_dataset_out"):
            experiment = report["experiments"][experiment_name]
            if experiment_name == "pooled_fit":
                evaluation_sets = (
                    ("all", experiment["evaluation"]),
                    ("correct", experiment["nominal_evaluation"]),
                )
                train_name = "+".join(experiment["train_datasets"])
            else:
                evaluation_sets = (
                    ("all", {
                        test_name: value["evaluation"]
                        for test_name, value in experiment.items()
                    }),
                    ("correct", {
                        test_name: value["nominal_evaluation"]
                        for test_name, value in experiment.items()
                    }),
                )
                train_name = "leave-one-out"
            for subset_name, evaluations in evaluation_sets:
                for test_name, by_source in evaluations.items():
                    for source, values in by_source.items():
                        row = values["parameters"].copy()
                        row.update(values["metrics"])
                        writer.writerow({
                            "experiment": experiment_name,
                            "subset": subset_name,
                            "train_datasets": train_name,
                            "test_dataset": test_name,
                            "source": source,
                            **{field: row.get(field, "") for field in fields[5:]},
                        })

    for name, dataset in report["datasets"].items():
        acceptance = dataset["acceptance"]
        print(
            "{}: valid={} quality={} correct/uncertain/incorrect={}/{}/{} accepted={} "
            "false_accept={}/{} ({:.3f}) recovery_events={} "
            "suspect_false_recovery={}".format(
                name, dataset["count"], dataset["quality_count"],
                dataset["correct_count"], dataset["uncertain_count"],
                dataset["incorrect_count"], acceptance["accepted_count"],
                acceptance["false_accept_count"], acceptance["bad_measurement_count"],
                acceptance["false_accept_rate_among_accepted"] or 0.0,
                dataset["recovery_audit"]["event_count"],
                dataset["recovery_audit"]["suspect_false_recovery_count"],
            )
        )
    print("Output JSON: {}".format(output_json))
    print("Output TSV : {}".format(output_tsv))


if __name__ == "__main__":
    main()
