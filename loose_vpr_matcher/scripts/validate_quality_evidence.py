#!/usr/bin/env python3
"""Offline validation of the Matcher candidate-quality evidence layer.

The validator deliberately does not change any online threshold.  It joins the
selected Matcher candidate in ``matcher_candidates*.tsv`` with the Fusion
diagnostic row for the same query, compares the map position with GT, and
evaluates a conservative evidence policy:

* the existing geometry gate (the runtime Matcher minimums);
* at least two of three primary support signals (inliers, raw matches,
  spatial inlier coverage);
* optional context evidence (principal-point support, retrieval rank/margin,
  temporal consistency, and predicted-tile proximity).

Missing context is treated as unknown, not as negative evidence.  This is
important for global candidates, for which no VIO prediction may exist.  GT is
used only as an offline label; no GT-derived value is emitted as a runtime
parameter.
"""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

# Reuse the tested ECEF/ENU conversion and interpolation implementation from
# the per-candidate covariance audit.  Both scripts are installed together.
from analyze_matcher_covariance import interpolate_xy, load_ground_truth


def finite(value):
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def integer(row, name, default=0):
    value = finite(row.get(name))
    return int(value) if value is not None else default


def source_id(row):
    """Accept both the numeric message enum and diagnostic source names."""
    raw = row.get("source")
    if isinstance(raw, str):
        name = raw.strip().lower()
        if name == "global":
            return 1
        if name == "prediction":
            return 2
    return integer(row, "source")


def read_tsv(path):
    with Path(path).open("r", encoding="utf-8") as stream:
        first = stream.readline()
        if not first:
            raise ValueError("TSV is empty: {}".format(path))
        header = first.lstrip("# ").rstrip("\n").split("\t")
        return header, list(csv.DictReader(stream, fieldnames=header, delimiter="\t"))


def contract_key(row):
    """Use the VIO epoch as well as query_id; query ids may restart after VIO reset."""
    return (row.get("vio_epoch", ""), row.get("query_id", ""))


def join_candidates(diagnostic_rows, candidate_path):
    """Attach the selected candidate fields to each Fusion diagnostic row."""
    if candidate_path is None:
        return diagnostic_rows, {"candidate_file": None, "matched": 0, "missing": len(diagnostic_rows)}
    _, candidate_rows = read_tsv(candidate_path)
    selected = {
        contract_key(row): row
        for row in candidate_rows
        if integer(row, "selected") == 1
    }
    # Older Fusion diagnostics did not persist vio_epoch.  Permit a
    # query-id-only fallback only when that id is unique in the candidate TSV;
    # this avoids silently pairing rows from different VIO epochs.
    by_query = {}
    for row in selected.values():
        by_query.setdefault(row.get("query_id", ""), []).append(row)
    joined = []
    matched = 0
    for row in diagnostic_rows:
        result = dict(row)
        candidate = selected.get(contract_key(row))
        if candidate is None and not row.get("vio_epoch"):
            candidates = by_query.get(row.get("query_id", ""), [])
            candidate = candidates[0] if len(candidates) == 1 else None
        if candidate is not None:
            matched += 1
            result.update({"candidate_" + key: value for key, value in candidate.items()})
        joined.append(result)
    return joined, {
        "candidate_file": str(Path(candidate_path).resolve()),
        "matched": matched,
        "missing": len(diagnostic_rows) - matched,
    }


def value(row, candidate_name, diagnostic_name=None):
    """Read a candidate field, falling back to its diagnostic spelling."""
    result = finite(row.get("candidate_" + candidate_name))
    if result is not None:
        return result
    if diagnostic_name is None:
        diagnostic_name = candidate_name
    return finite(row.get(diagnostic_name))


def bool_value(row, candidate_name, diagnostic_name=None):
    result = value(row, candidate_name, diagnostic_name)
    return None if result is None else bool(int(result))


def evaluate_row(row, args, gt_timestamps, gt_xy, offset):
    """Create one labelled/evidence-scored row, or None without GT support."""
    if integer(row, "matcher_status") != 1:
        return None
    timestamp = finite(row.get("timestamp"))
    east = finite(row.get("measurement_east_m"))
    north = finite(row.get("measurement_north_m"))
    if timestamp is None or east is None or north is None:
        return None
    truth = interpolate_xy(timestamp + offset, gt_timestamps, gt_xy)
    if truth is None:
        return None
    position = np.asarray([east, north], dtype=np.float64)
    error_m = float(np.linalg.norm(position - truth))

    raw_matches = value(row, "raw_matches", "raw_match_count")
    inliers = value(row, "inliers", "inlier_count")
    inlier_ratio = value(row, "inlier_ratio")
    rmse = value(row, "reprojection_rmse_px")
    coverage = value(row, "inlier_coverage")
    geometry_values = (raw_matches, inliers, inlier_ratio, rmse, coverage)
    geometry_pass = (
        all(item is not None for item in geometry_values)
        and raw_matches >= args.min_raw_matches
        and inliers >= args.min_inliers
        and inlier_ratio >= args.min_inlier_ratio
        and rmse <= args.max_reprojection_rmse_px
        and coverage >= args.min_inlier_coverage
    )

    primary = (
        int(inliers is not None and inliers >= args.support_inliers),
        int(raw_matches is not None and raw_matches >= args.support_raw_matches),
        int(coverage is not None and coverage >= args.support_coverage),
    )
    primary_votes = sum(primary)

    principal_strong = bool_value(row, "principal_support_strong")
    principal_local = value(row, "principal_local_inlier_count")
    principal_support = None
    if principal_strong is not None or principal_local is not None:
        principal_support = bool(principal_strong) if principal_strong is not None else False
        if principal_local is not None:
            principal_support = principal_support or principal_local >= args.support_principal_local

    rank = value(row, "retrieval_rank")
    rank1 = None if rank is None else rank <= args.max_retrieval_rank
    retrieval_margin = value(row, "retrieval_margin")
    retrieval_margin_support = (
        retrieval_margin >= args.min_retrieval_margin
        if retrieval_margin is not None else None
    )

    temporal_evaluated = bool_value(row, "temporal_consistency_evaluated")
    temporal_reference = bool_value(row, "temporal_reference_valid")
    temporal_consistent = bool_value(row, "temporal_consistent")
    temporal_support = (
        temporal_consistent
        if temporal_evaluated is True and temporal_reference is True
        else None
    )

    prediction_valid = bool_value(row, "prediction_valid")
    predicted_distance = value(row, "predicted_tile_distance_m")
    predicted_close = (
        predicted_distance <= args.max_predicted_tile_distance_m
        if prediction_valid is True and predicted_distance is not None
        else None
    )

    # Primary support is always counted.  Context contributes only when it is
    # known; unknown context is neutral rather than an implicit rejection.
    evidence_score = primary_votes
    for evidence in (
        principal_support,
        rank1,
        retrieval_margin_support,
        temporal_support,
        predicted_close,
    ):
        if evidence is True:
            evidence_score += 1
    evidence_pass = geometry_pass and primary_votes >= args.min_primary_votes and evidence_score >= args.min_evidence_score

    if error_m <= args.correct_error_max_m:
        label = "correct"
    elif error_m <= args.incorrect_error_min_m:
        label = "uncertain"
    else:
        label = "incorrect"
    return {
        "timestamp": timestamp,
        "query_id": integer(row, "query_id"),
        "source": source_id(row),
        "error_m": error_m,
        "label": label,
        "geometry_pass": geometry_pass,
        "primary_votes": primary_votes,
        "principal_support": principal_support,
        "rank1": rank1,
        "retrieval_margin_support": retrieval_margin_support,
        "temporal_support": temporal_support,
        "predicted_close": predicted_close,
        "evidence_score": evidence_score,
        "evidence_pass": evidence_pass,
        "raw_matches": raw_matches,
        "inliers": inliers,
        "inlier_coverage": coverage,
        "retrieval_rank": rank,
        "predicted_tile_distance_m": predicted_distance,
    }


def stats(rows, predicate):
    selected = [row for row in rows if predicate(row)]
    correct = [row for row in selected if row["label"] == "correct"]
    uncertain = [row for row in selected if row["label"] == "uncertain"]
    incorrect = [row for row in selected if row["label"] == "incorrect"]
    total_correct = sum(row["label"] == "correct" for row in rows)
    total_incorrect = sum(row["label"] == "incorrect" for row in rows)
    errors = np.asarray([row["error_m"] for row in selected], dtype=np.float64)
    return {
        "candidate_count": len(rows),
        "pass_count": len(selected),
        "pass_rate": float(len(selected)) / len(rows) if rows else 0.0,
        "correct_count": len(correct),
        "uncertain_count": len(uncertain),
        "incorrect_count": len(incorrect),
        "correct_recall": float(len(correct)) / total_correct if total_correct else None,
        "false_accept_count": len(incorrect),
        "false_accept_rate": float(len(incorrect)) / len(selected) if selected else 0.0,
        "false_reject_count": total_correct - len(correct),
        "false_reject_rate": (
            float(total_correct - len(correct)) / total_correct if total_correct else None
        ),
        "error_rmse_m": float(math.sqrt(np.mean(errors * errors))) if errors.size else None,
        "error_p95_m": float(np.quantile(errors, 0.95)) if errors.size else None,
    }


def source_name(source):
    return {1: "global", 2: "prediction"}.get(source, "unknown")


def context_summary(rows):
    """Report availability and contradiction rates of non-geometric context."""
    result = {}
    for field in (
        "principal_support", "rank1", "retrieval_margin_support",
        "temporal_support", "predicted_close",
    ):
        known = [row[field] for row in rows if row[field] is not None]
        result[field] = {
            "known_count": len(known),
            "unknown_count": len(rows) - len(known),
            "positive_count": sum(value is True for value in known),
            "negative_count": sum(value is False for value in known),
        }
    return result


def parse_dataset(values):
    name, diagnostics, candidates, ground_truth, offset = values
    return {
        "name": name,
        "diagnostics": Path(diagnostics),
        "candidates": Path(candidates) if candidates not in ("-", "none", "None") else None,
        "ground_truth": Path(ground_truth),
        "offset": float(offset),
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
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--dataset", action="append", nargs=5, required=True,
        metavar=("NAME", "DIAGNOSTICS", "CANDIDATES", "GT", "OFFSET"),
        help="repeat: dataset name, Fusion diagnostics TSV, selected-candidate TSV (or -), GT, time offset",
    )
    parser.add_argument("--output-json", type=Path, required=True)
    parser.add_argument("--output-tsv", type=Path, required=True)
    parser.add_argument("--output-rows-tsv", type=Path)
    parser.add_argument("--min-raw-matches", type=int, default=12)
    parser.add_argument("--min-inliers", type=int, default=12)
    parser.add_argument("--min-inlier-ratio", type=float, default=0.25)
    parser.add_argument("--max-reprojection-rmse-px", type=float, default=8.0)
    parser.add_argument("--min-inlier-coverage", type=float, default=0.02)
    # These are intentionally conservative diagnostic values.  They are not
    # written to a ROS YAML file and must not be treated as calibrated runtime
    # thresholds without a separate held-out study.
    parser.add_argument("--support-inliers", type=int, default=32)
    parser.add_argument("--support-raw-matches", type=int, default=50)
    parser.add_argument("--support-coverage", type=float, default=0.15)
    parser.add_argument("--support-principal-local", type=int, default=4)
    parser.add_argument("--min-primary-votes", type=int, default=2)
    parser.add_argument("--min-evidence-score", type=int, default=4)
    parser.add_argument("--max-retrieval-rank", type=int, default=1)
    parser.add_argument("--min-retrieval-margin", type=float, default=0.005)
    parser.add_argument("--max-predicted-tile-distance-m", type=float, default=40.0)
    parser.add_argument("--correct-error-max-m", type=float, default=5.0)
    parser.add_argument("--incorrect-error-min-m", type=float, default=8.0)
    args = parser.parse_args()
    if args.incorrect_error_min_m <= args.correct_error_max_m:
        parser.error("incorrect error threshold must exceed correct error threshold")
    if not 1 <= args.min_primary_votes <= 3:
        parser.error("min-primary-votes must be in [1, 3]")

    report = {
        "schema_version": 1,
        "label_definition": {
            "correct_error_max_m": args.correct_error_max_m,
            "incorrect_error_min_m": args.incorrect_error_min_m,
        },
        "runtime_geometry_gate": {
            "min_raw_matches": args.min_raw_matches,
            "min_inliers": args.min_inliers,
            "min_inlier_ratio": args.min_inlier_ratio,
            "max_reprojection_rmse_px": args.max_reprojection_rmse_px,
            "min_inlier_coverage": args.min_inlier_coverage,
        },
        "evidence_policy": {
            "primary_signals": ["inliers", "raw_matches", "inlier_coverage"],
            "support_inliers": args.support_inliers,
            "support_raw_matches": args.support_raw_matches,
            "support_coverage": args.support_coverage,
            "support_principal_local": args.support_principal_local,
            "min_primary_votes": args.min_primary_votes,
            "min_evidence_score": args.min_evidence_score,
            "max_retrieval_rank": args.max_retrieval_rank,
            "min_retrieval_margin": args.min_retrieval_margin,
            "max_predicted_tile_distance_m": args.max_predicted_tile_distance_m,
            "unknown_context": "neutral",
        },
        "datasets": {},
    }
    row_output = []

    for values in args.dataset:
        dataset = parse_dataset(values)
        gt_timestamps, gt_xy, _, _ = load_ground_truth(dataset["ground_truth"], None, None)
        _, diagnostic_rows = read_tsv(dataset["diagnostics"])
        joined, join_info = join_candidates(diagnostic_rows, dataset["candidates"])
        rows = []
        for row in joined:
            evaluated = evaluate_row(row, args, gt_timestamps, gt_xy, dataset["offset"])
            if evaluated is not None:
                evaluated["dataset"] = dataset["name"]
                rows.append(evaluated)
                row_output.append(evaluated)

        by_source = {}
        for source in sorted(set(row["source"] for row in rows)):
            source_rows = [row for row in rows if row["source"] == source]
            by_source[source_name(source)] = {
                "baseline": stats(source_rows, lambda row: True),
                "geometry_gate": stats(source_rows, lambda row: row["geometry_pass"]),
                "evidence_policy": stats(source_rows, lambda row: row["evidence_pass"]),
            }
        report["datasets"][dataset["name"]] = {
            "diagnostics": str(dataset["diagnostics"].resolve()),
            "ground_truth": str(dataset["ground_truth"].resolve()),
            "offset_sec": dataset["offset"],
            "join": join_info,
            "baseline": stats(rows, lambda row: True),
            "geometry_gate": stats(rows, lambda row: row["geometry_pass"]),
            "evidence_policy": stats(rows, lambda row: row["evidence_pass"]),
            "label_counts": {
                label: sum(row["label"] == label for row in rows)
                for label in ("correct", "uncertain", "incorrect")
            },
            "by_source": by_source,
            "context": context_summary(rows),
            "sweep": {
                "min_evidence_score": {
                    str(score): stats(
                        rows,
                        lambda row, score=score: (
                            row["geometry_pass"]
                            and row["primary_votes"] >= args.min_primary_votes
                            and row["evidence_score"] >= score
                        ),
                    )
                    for score in range(2, 8)
                },
                "min_primary_votes": {
                    str(votes): stats(
                        rows,
                        lambda row, votes=votes: (
                            row["geometry_pass"]
                            and row["primary_votes"] >= votes
                            and row["evidence_score"] >= args.min_evidence_score
                        ),
                    )
                    for votes in range(1, 4)
                },
            },
            "score_histogram": {
                str(score): sum(row["evidence_score"] == score for row in rows)
                for score in sorted(set(row["evidence_score"] for row in rows))
            },
        }

    # Pooled view is descriptive only; unlike an online classifier it does not
    # tune thresholds on these same labels.
    pooled = row_output
    report["pooled"] = {
        "baseline": stats(pooled, lambda row: True),
        "geometry_gate": stats(pooled, lambda row: row["geometry_pass"]),
        "evidence_policy": stats(pooled, lambda row: row["evidence_pass"]),
    }

    args.output_json.parent.mkdir(parents=True, exist_ok=True)
    args.output_tsv.parent.mkdir(parents=True, exist_ok=True)
    with args.output_json.open("w", encoding="utf-8") as stream:
        json.dump(json_safe(report), stream, indent=2, sort_keys=True)
        stream.write("\n")
    fields = [
        "dataset", "policy", "source", "candidate_count", "pass_count", "pass_rate",
        "correct_count", "uncertain_count", "incorrect_count", "correct_recall",
        "false_accept_count", "false_accept_rate", "false_reject_count", "false_reject_rate",
        "error_rmse_m", "error_p95_m",
    ]
    with args.output_tsv.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, delimiter="\t")
        writer.writeheader()
        for name, dataset_report in report["datasets"].items():
            for source, values in [("all", {
                "baseline": dataset_report["baseline"],
                "geometry_gate": dataset_report["geometry_gate"],
                "evidence_policy": dataset_report["evidence_policy"],
            })] + list(dataset_report["by_source"].items()):
                for policy, result in values.items():
                    writer.writerow({"dataset": name, "policy": policy, "source": source, **{
                        field: result.get(field, "") for field in fields[3:]
                    }})
        for policy, result in report["pooled"].items():
            writer.writerow({"dataset": "pooled", "policy": policy, "source": "all", **{
                field: result.get(field, "") for field in fields[3:]
            }})

    if args.output_rows_tsv:
        args.output_rows_tsv.parent.mkdir(parents=True, exist_ok=True)
        row_fields = [
            "dataset", "timestamp", "query_id", "source", "error_m", "label",
            "geometry_pass", "primary_votes", "principal_support", "rank1",
            "retrieval_margin_support",
            "temporal_support", "predicted_close", "evidence_score", "evidence_pass",
            "raw_matches", "inliers", "inlier_coverage", "retrieval_rank",
            "predicted_tile_distance_m",
        ]
        with args.output_rows_tsv.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=row_fields, delimiter="\t")
            writer.writeheader()
            writer.writerows({field: row.get(field, "") for field in row_fields} for row in row_output)

    for name, dataset_report in report["datasets"].items():
        baseline = dataset_report["baseline"]
        evidence = dataset_report["evidence_policy"]
        print(
            "{}: candidates={} correct/uncertain/incorrect={}/{}/{}; "
            "evidence_pass={}/{} recall={:.3f} false_accept={}/{} ({:.3f})".format(
                name, baseline["candidate_count"],
                dataset_report["label_counts"]["correct"],
                dataset_report["label_counts"]["uncertain"],
                dataset_report["label_counts"]["incorrect"],
                evidence["pass_count"], baseline["candidate_count"],
                evidence["correct_recall"] or 0.0,
                evidence["false_accept_count"], evidence["pass_count"],
                evidence["false_accept_rate"],
            )
        )
    print("Output JSON: {}".format(args.output_json))
    print("Output TSV : {}".format(args.output_tsv))
    if args.output_rows_tsv:
        print("Output rows: {}".format(args.output_rows_tsv))


if __name__ == "__main__":
    main()
