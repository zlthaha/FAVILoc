#!/usr/bin/env python3
"""Offline quality separation of correct and incorrect Retrieval/Matcher candidates."""

import argparse
import csv
import json
import math
import re
from collections import Counter
from pathlib import Path

TILE_RE = re.compile(r"@[^@]*@([-+]?\d+(?:\.\d+)?)@([-+]?\d+(?:\.\d+)?)@")


def parse_args():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--candidates", required=True)
    p.add_argument("--gt", required=True)
    p.add_argument("--output-prefix", required=True)
    p.add_argument("--tile-radius-m", type=float, default=85.0)
    return p.parse_args()


def num(row, key):
    try:
        value = float((row.get(key, "") or "").strip())
        return value if math.isfinite(value) else None
    except (TypeError, ValueError):
        return None


def metric_value(row, key):
    aliases = {
        "retrieval_score": ("retrieval_score", "ranking_score", "raw_dino_score"),
    }
    for name in aliases.get(key, (key,)):
        value = num(row, name)
        if value is not None:
            return value
    return None


def read_tsv(path):
    with Path(path).open("r", encoding="utf-8") as stream:
        header = stream.readline().lstrip("# ").rstrip("\n").split("\t")
        return list(csv.DictReader(stream, fieldnames=header, delimiter="\t"))


def ecef_frame(origin):
    x, y, z = origin
    lon = math.atan2(y, x)
    horizontal = math.hypot(x, y)
    a, e2 = 6378137.0, 6.69437999014e-3
    lat = math.atan2(z, horizontal * (1.0 - e2))
    for _ in range(12):
        sl = math.sin(lat)
        n = a / math.sqrt(1.0 - e2 * sl * sl)
        alt = horizontal / max(1e-12, math.cos(lat)) - n
        lat = math.atan2(z, horizontal * (1.0 - e2 * n / max(1.0, n + alt)))
    return lat, lon


def ecef_to_enu(point, origin, frame):
    lat, lon = frame
    sl, cl, so, co = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
    d = [point[i] - origin[i] for i in range(3)]
    return [
        -so * d[0] + co * d[1],
        -sl * co * d[0] - sl * so * d[1] + cl * d[2],
    ]


def geodetic_to_ecef(lon_deg, lat_deg):
    lon, lat = math.radians(lon_deg), math.radians(lat_deg)
    a, e2 = 6378137.0, 6.69437999014e-3
    sl, cl = math.sin(lat), math.cos(lat)
    n = a / math.sqrt(1.0 - e2 * sl * sl)
    return [n * cl * math.cos(lon), n * cl * math.sin(lon), n * (1.0 - e2) * sl]


def load_gt(path):
    values = []
    with Path(path).open("r", encoding="utf-8") as stream:
        for line in stream:
            f = line.strip().split()
            if not f or f[0].startswith("#") or len(f) < 4:
                continue
            values.append([float(f[0]), float(f[1]), float(f[2]), float(f[3])])
    values.sort(key=lambda v: v[0])
    origin = values[0][1:4]
    is_ecef = max(math.sqrt(sum(x * x for x in v[1:4])) for v in values) > 1e6
    frame = ecef_frame(origin) if is_ecef else None
    positions = []
    for v in values:
        if is_ecef:
            positions.append(ecef_to_enu(v[1:4], origin, frame))
        else:
            positions.append([v[1] - origin[0], v[2] - origin[1]])
    return [v[0] for v in values], positions, origin, frame


def interpolate(t, times, positions):
    if t < times[0] or t > times[-1]:
        return None
    right = 0
    while right < len(times) and times[right] < t:
        right += 1
    if right == 0:
        return positions[0]
    if right == len(times):
        return positions[-1]
    left = right - 1
    alpha = (t - times[left]) / max(1e-12, times[right] - times[left])
    return [positions[left][j] * (1 - alpha) + positions[right][j] * alpha
            for j in range(2)]


def tile_xy(tile_id, origin, frame):
    match = TILE_RE.search(tile_id or "")
    if not match:
        return None
    point = geodetic_to_ecef(float(match.group(1)), float(match.group(2)))
    if frame is None:
        return [float(match.group(1)), float(match.group(2))]
    return ecef_to_enu(point, origin, frame)


def auc(values, labels, higher_is_better=True):
    pairs = [(v, y) for v, y in zip(values, labels) if v is not None]
    positives = sum(y for _, y in pairs)
    negatives = len(pairs) - positives
    if not positives or not negatives:
        return None
    if not higher_is_better:
        pairs = [(-v, y) for v, y in pairs]
    ordered = sorted(pairs, key=lambda p: p[0])
    rank_sum = 0.0
    for rank, (_, label) in enumerate(ordered, 1):
        if label:
            rank_sum += rank
    return (rank_sum - positives * (positives + 1) / 2.0) / (positives * negatives)


def stats(values):
    values = sorted(v for v in values if v is not None)
    if not values:
        return {"count": 0}
    def percentile(q):
        index = (len(values) - 1) * q
        low, high = int(index), min(len(values) - 1, int(index) + 1)
        return values[low] + (values[high] - values[low]) * (index - low)
    return {"count": len(values), "median": percentile(.5),
            "p05": percentile(.05), "p95": percentile(.95),
            "mean": sum(values) / len(values), "max": values[-1]}


def main():
    a = parse_args()
    rows = read_tsv(Path(a.candidates))
    times, positions, origin, frame = load_gt(Path(a.gt))
    metrics = (
        # DINO distance/score is lower-is-better; margins and geometric
        # support metrics are higher-is-better.
        ("retrieval_score", False), ("retrieval_margin", True),
        ("candidate_prediction_distance_m", False), ("position_prior_pass", True),
        ("raw_matches", True), ("inliers", True), ("inlier_ratio", True),
        ("reprojection_rmse_px", False), ("inlier_coverage", True),
        ("sigma_m", False), ("selected_clustered_sigma_m", False),
        ("selected_cluster_spread_m", False),
    )
    records = []
    for row in rows:
        t = num(row, "timestamp")
        gt = interpolate(t, times, positions) if t is not None else None
        tile = tile_xy(row.get("tile_id", ""), origin, frame)
        if gt is None or tile is None:
            continue
        if frame is None:
            distance = math.hypot(tile[0] - gt[0], tile[1] - gt[1])
        else:
            distance = math.hypot(tile[0] - gt[0], tile[1] - gt[1])
        record = {
            "timestamp": t, "query_id": row.get("query_id", ""),
            "tile_id": row.get("tile_id", ""), "source": row.get("source", ""),
            "retrieval_rank": num(row, "retrieval_rank"),
            "tile_gt_distance_m": distance,
            "correct": int(distance <= a.tile_radius_m),
        }
        for key, _ in metrics:
            record[key] = metric_value(row, key)
        records.append(record)

    summary = {"candidates": len(records), "tile_radius_m": a.tile_radius_m,
               "correct": sum(r["correct"] for r in records),
               "incorrect": sum(not r["correct"] for r in records),
               "metrics": {}}
    for key, higher in metrics:
        values = [r[key] for r in records]
        labels = [r["correct"] for r in records]
        summary["metrics"][key] = {
            "correct": stats([r[key] for r in records if r["correct"]]),
            "incorrect": stats([r[key] for r in records if not r["correct"]]),
            "auc_correct": auc(values, labels, higher),
        }
    summary["group_counts"] = dict(Counter(
        (r["source"] or "unknown") for r in records))
    prefix = Path(a.output_prefix)
    prefix.parent.mkdir(parents=True, exist_ok=True)
    with prefix.with_suffix(".json").open("w", encoding="utf-8") as stream:
        json.dump(summary, stream, ensure_ascii=False, indent=2)
    fields = list(records[0].keys()) if records else ["query_id", "correct"]
    with prefix.with_suffix(".tsv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, delimiter="\t")
        writer.writeheader(); writer.writerows(records)
    print("candidates: {} correct={} incorrect={}".format(
        len(records), summary["correct"], summary["incorrect"]))
    for key, value in summary["metrics"].items():
        print("{}: AUC={}".format(key, value["auc_correct"]))
    print("wrote: {}".format(prefix.with_suffix(".json")))
    print("wrote: {}".format(prefix.with_suffix(".tsv")))


if __name__ == "__main__":
    main()
