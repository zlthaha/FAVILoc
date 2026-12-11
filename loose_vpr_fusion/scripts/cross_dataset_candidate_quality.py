#!/usr/bin/env python3
"""Cross-dataset leave-one-out validation for the candidate quality gate.

The gate is learned on one candidate log and evaluated on another. GT is used
only to label tile centres offline; no runtime configuration is modified.
"""

import argparse
import csv
import json
import math
from pathlib import Path

from analyze_candidate_quality import load_gt, metric_value, num, read_tsv, tile_xy, interpolate


FEATURES = (
    ("retrieval_score", False),       # lower is better
    ("retrieval_margin", True),
    ("raw_matches", True),
    ("inliers", True),
    ("inlier_ratio", True),
    ("inlier_coverage", True),
)


def parse_args():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--train-candidates", required=True)
    p.add_argument("--train-gt", required=True)
    p.add_argument("--test-candidates", required=True)
    p.add_argument("--test-gt", required=True)
    p.add_argument("--output-prefix", required=True)
    p.add_argument("--tile-radius-m", type=float, default=85.0)
    p.add_argument("--min-recall", type=float, default=0.05,
                   help="Minimum training recall when selecting a gate.")
    return p.parse_args()


def labels(candidates, gt_path, radius):
    times, positions, origin, frame = load_gt(Path(gt_path))
    result = []
    for row in read_tsv(Path(candidates)):
        stamp = num(row, "timestamp")
        tile = tile_xy(row.get("tile_id", ""), origin, frame)
        truth = interpolate(stamp, times, positions) if stamp is not None else None
        if tile is None or truth is None:
            continue
        distance = math.hypot(tile[0] - truth[0], tile[1] - truth[1])
        item = {"query_id": row.get("query_id", ""),
                "tile_id": row.get("tile_id", ""),
                "correct": int(distance <= radius),
                "tile_gt_distance_m": distance}
        for key, _ in FEATURES:
            item[key] = metric_value(row, key)
        result.append(item)
    return result


def candidates(values):
    finite = sorted(set(value for value in values if value is not None))
    if len(finite) <= 64:
        return finite
    indices = [round(i * (len(finite) - 1) / 63.0) for i in range(64)]
    return [finite[index] for index in indices]


def predict(rows, thresholds):
    output = []
    for row in rows:
        passed = True
        used = 0
        for key, higher_is_better in FEATURES:
            threshold = thresholds.get(key)
            value = row.get(key)
            if threshold is None or value is None:
                continue
            used += 1
            passed = passed and (
                value >= threshold if higher_is_better else value <= threshold)
        output.append(int(passed and used > 0))
    return output


def quality_metrics(rows, predictions):
    tp = sum(pred and row["correct"] for row, pred in zip(rows, predictions))
    fp = sum(pred and not row["correct"] for row, pred in zip(rows, predictions))
    fn = sum((not pred) and row["correct"] for row, pred in zip(rows, predictions))
    tn = sum((not pred) and not row["correct"] for row, pred in zip(rows, predictions))
    selected = tp + fp
    positives = tp + fn
    return {
        "rows": len(rows), "correct": positives,
        "incorrect": fp + tn, "selected": selected,
        "precision": tp / selected if selected else None,
        "recall": tp / positives if positives else None,
        "false_accept_rate_among_selected": fp / selected if selected else None,
        "false_reject_rate_among_correct": fn / positives if positives else None,
        "confusion": {"tp": tp, "fp": fp, "fn": fn, "tn": tn},
    }


def score(metrics):
    # F0.5 favours precision because accepting a wrong tile is more harmful
    # than temporarily dropping a weak candidate.
    precision = metrics["precision"] or 0.0
    recall = metrics["recall"] or 0.0
    if precision + recall == 0.0:
        return 0.0
    return 1.25 * precision * recall / (0.25 * precision + recall)


def learn_thresholds(rows, min_recall):
    thresholds = {}
    diagnostics = {}
    for key, higher_is_better in FEATURES:
        values = candidates([row[key] for row in rows])
        best = None
        for threshold in values:
            trial = {key: threshold}
            prediction = predict(rows, trial)
            result = quality_metrics(rows, prediction)
            if (result["recall"] or 0.0) < min_recall:
                continue
            candidate = (score(result), result["precision"] or 0.0,
                         result["recall"] or 0.0, threshold)
            if best is None or candidate[:3] > best[:3]:
                best = candidate
        if best is None:
            thresholds[key] = None
            diagnostics[key] = {"threshold": None}
        else:
            thresholds[key] = best[3]
            diagnostics[key] = {
                "threshold": best[3], "direction": ">=" if higher_is_better else "<=",
                "train_precision": best[1], "train_recall": best[2],
                "train_f0_5": best[0],
            }
    # Evaluate the conjunction of all individually learned thresholds. If a
    # feature has no finite value, it is omitted rather than rejecting all.
    joint = quality_metrics(rows, predict(rows, thresholds))
    diagnostics["joint"] = joint
    return thresholds, diagnostics


def main():
    a = parse_args()
    train = labels(a.train_candidates, a.train_gt, a.tile_radius_m)
    test = labels(a.test_candidates, a.test_gt, a.tile_radius_m)
    thresholds, training = learn_thresholds(train, a.min_recall)
    train_result = quality_metrics(train, predict(train, thresholds))
    test_result = quality_metrics(test, predict(test, thresholds))
    summary = {
        "train_candidates": a.train_candidates, "train_gt": a.train_gt,
        "test_candidates": a.test_candidates, "test_gt": a.test_gt,
        "tile_radius_m": a.tile_radius_m, "min_recall": a.min_recall,
        "thresholds": thresholds, "per_feature_training": training,
        "train": train_result, "test": test_result,
    }
    prefix = Path(a.output_prefix)
    prefix.parent.mkdir(parents=True, exist_ok=True)
    json_path = Path(str(prefix) + ".json")
    tsv_path = Path(str(prefix) + ".tsv")
    with json_path.open("w", encoding="utf-8") as stream:
        json.dump(summary, stream, ensure_ascii=False, indent=2)
    with tsv_path.open("w", encoding="utf-8", newline="") as stream:
        fields = list(test[0].keys()) + ["gate_pass"] if test else ["query_id", "gate_pass"]
        writer = csv.DictWriter(stream, fieldnames=fields, delimiter="\t")
        writer.writeheader()
        for row, passed in zip(test, predict(test, thresholds)):
            output = dict(row); output["gate_pass"] = passed; writer.writerow(output)
    print("train: rows={} precision={} recall={} false_accept={}".format(
        train_result["rows"], train_result["precision"], train_result["recall"],
        train_result["false_accept_rate_among_selected"]))
    print("test:  rows={} precision={} recall={} false_accept={}".format(
        test_result["rows"], test_result["precision"], test_result["recall"],
        test_result["false_accept_rate_among_selected"]))
    print("thresholds: {}".format(thresholds))
    print("wrote: {}".format(json_path))
    print("wrote: {}".format(tsv_path))


if __name__ == "__main__":
    main()
