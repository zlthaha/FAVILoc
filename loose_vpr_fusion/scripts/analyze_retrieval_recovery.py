#!/usr/bin/env python3
"""Attribute recovery failures to Retrieval, Matcher, or Fusion gates.

The script joins Retrieval candidates, Matcher candidate rows, and Fusion
diagnostics by query_id. Ground truth is used only offline to label whether a
retrieved tile covers the true position; it never changes runtime behavior.
"""

import argparse
import csv
import json
import math
import re
from collections import Counter
from pathlib import Path

TILE_RE = re.compile(r"@[^@]*@([-+]?\d+(?:\.\d+)?)@([-+]?\d+(?:\.\d+)?)@")


def args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--retrieval", required=True)
    parser.add_argument("--matcher", required=True)
    parser.add_argument("--diagnostics", required=True)
    parser.add_argument("--gt", required=True)
    parser.add_argument("--output-prefix", required=True)
    parser.add_argument("--tile-radius-m", type=float, default=85.0)
    parser.add_argument("--episode-gap-sec", type=float, default=2.0)
    return parser.parse_args()


def number(row, key):
    try:
        value = float((row.get(key, "") or "").strip())
        return value if math.isfinite(value) else None
    except (TypeError, ValueError):
        return None


def integer(row, key):
    value = number(row, key)
    return int(value) if value is not None else 0


def enabled(row, key):
    return (row.get(key, "") or "").strip().lower() in ("1", "true", "yes")


def read_tsv(path):
    with Path(path).open("r", encoding="utf-8") as stream:
        header = stream.readline().lstrip("# ").rstrip("\n").split("\t")
        rows = list(csv.DictReader(stream, fieldnames=header, delimiter="\t"))
    return rows


def ecef_to_enu(points):
    origin = points[0]
    x, y, z = origin
    lon = math.atan2(y, x)
    horizontal = math.hypot(x, y)
    a, e2 = 6378137.0, 6.69437999014e-3
    lat = math.atan2(z, horizontal * (1.0 - e2))
    for _ in range(12):
        sin_lat = math.sin(lat)
        n = a / math.sqrt(1.0 - e2 * sin_lat * sin_lat)
        altitude = horizontal / max(1.0e-12, math.cos(lat)) - n
        lat = math.atan2(
            z, horizontal * (1.0 - e2 * n / max(1.0, n + altitude)))
    sl, cl, so, co = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
    rotation = [[-so, co, 0.0], [-sl * co, -sl * so, cl],
                [cl * co, cl * so, sl]]
    result = []
    for point in points:
        delta = [point[i] - origin[i] for i in range(3)]
        result.append([sum(rotation[j][i] * delta[i] for i in range(3))
                       for j in range(3)])
    return result


def geodetic_to_ecef(longitude_deg, latitude_deg, altitude_m=0.0):
    """Convert a tile centre (WGS-84) to ECEF metres."""
    a, e2 = 6378137.0, 6.69437999014e-3
    lon = math.radians(longitude_deg)
    lat = math.radians(latitude_deg)
    sin_lat, cos_lat = math.sin(lat), math.cos(lat)
    n = a / math.sqrt(1.0 - e2 * sin_lat * sin_lat)
    return [
        (n + altitude_m) * cos_lat * math.cos(lon),
        (n + altitude_m) * cos_lat * math.sin(lon),
        (n * (1.0 - e2) + altitude_m) * sin_lat,
    ]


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
    values.sort(key=lambda value: value[0])
    positions = [value[1:4] for value in values]
    origin_ecef = positions[0][:]
    if max(sum(value * value for value in point) ** 0.5 for point in positions) > 1e6:
        positions = ecef_to_enu(positions)
    origin = positions[0]
    positions = [[point[0] - origin[0], point[1] - origin[1]]
                 for point in positions]
    return [value[0] for value in values], positions, origin_ecef


def interpolate(timestamp, times, positions):
    if timestamp < times[0] or timestamp > times[-1]:
        return None
    right = 0
    while right < len(times) and times[right] < timestamp:
        right += 1
    if right == 0:
        return positions[0]
    if right == len(times):
        return positions[-1]
    left = right - 1
    span = times[right] - times[left]
    fraction = 0.0 if span <= 0.0 else (timestamp - times[left]) / span
    return [positions[left][axis] * (1.0 - fraction) +
            positions[right][axis] * fraction for axis in range(2)]


def tile_position(tile_id):
    match = TILE_RE.search(tile_id or "")
    if not match:
        return None
    return float(match.group(1)), float(match.group(2))


def distance_m(lon_a, lat_a, lon_b, lat_b):
    scale = 111320.0
    east = (lon_a - lon_b) * scale * math.cos(math.radians((lat_a + lat_b) * 0.5))
    north = (lat_a - lat_b) * scale
    return math.hypot(east, north)


def recovery_active(row):
    return (
        (row.get("observation_role", "") or "").strip() == "recovery"
        or enabled(row, "recovery_required")
        or enabled(row, "global_probe_active")
    )


def classify(row, retrieval_rows, matcher_rows, gt_xy, origin_ecef, radius):
    query_id = row.get("query_id", "")
    candidates = retrieval_rows.get(query_id, [])
    matchers = matcher_rows.get(query_id, [])
    tile_distances = []
    for candidate in candidates:
        tile = tile_position(candidate.get("tile_id", ""))
        if tile is None or gt_xy is None:
            continue
        tile_ecef = geodetic_to_ecef(tile[0], tile[1])
        tile_enu = ecef_to_enu([origin_ecef, tile_ecef])[1]
        tile_distances.append((
            math.hypot(tile_enu[0] - gt_xy[0], tile_enu[1] - gt_xy[1]),
            integer(candidate, "ordered_rank"), candidate.get("tile_id", "")))
    tile_distances.sort(key=lambda value: (value[1] == 0, value[1], value[0]))
    top = min(tile_distances, key=lambda value: value[1]) if tile_distances else None
    best = min(tile_distances, key=lambda value: value[0]) if tile_distances else None
    top1_distance = top[0] if top else None
    best_distance = best[0] if best else None
    top1_correct = top1_distance is not None and top1_distance <= radius
    candidate_available = best_distance is not None and best_distance <= radius
    selected_tile = row.get("tile_id", "") or ""
    selected_match = next(
        (candidate for candidate in matchers
         if candidate.get("tile_id", "") == selected_tile), None)
    if selected_match is None and matchers:
        selected_match = next(
            (candidate for candidate in matchers if enabled(candidate, "selected")),
            matchers[0])
    status = integer(row, "matcher_status")
    accepted = enabled(row, "accepted")
    if not candidates:
        category = "no_retrieval_record"
    elif not candidate_available:
        category = "retrieval_candidate_misses_gt"
    elif not top1_correct:
        category = "retrieval_ranking_error"
    elif status != 1:
        category = "matcher_geometric_failure"
    elif not accepted and number(row, "innovation_m") is not None:
        category = "fusion_innovation_gate"
    elif not accepted:
        category = "fusion_rejected_other"
    else:
        category = "accepted"
    return {
        "timestamp": number(row, "timestamp"), "query_id": query_id,
        "source": row.get("source", ""),
        "observation_role": row.get("observation_role", ""),
        "tile_id": selected_tile, "category": category,
        "retrieval_candidate_count": len(candidates),
        "retrieval_top1_distance_m": top1_distance,
        "retrieval_best_distance_m": best_distance,
        "retrieval_top1_correct": int(top1_correct),
        "retrieval_any_candidate_correct": int(candidate_available),
        "matcher_status": status,
        "matcher_raw_matches": integer(selected_match, "raw_matches") if selected_match else 0,
        "matcher_inliers": integer(selected_match, "inliers") if selected_match else 0,
        "matcher_inlier_ratio": number(selected_match, "inlier_ratio") if selected_match else None,
        "matcher_rmse_px": number(selected_match, "reprojection_rmse_px") if selected_match else None,
        "matcher_coverage": number(selected_match, "inlier_coverage") if selected_match else None,
        "accepted": int(accepted), "innovation_m": number(row, "innovation_m"),
        "innovation_chi2": number(row, "innovation_chi2"),
        "detail": (row.get("detail", "") or "").strip(),
    }


def main():
    options = args()
    diagnostics = read_tsv(Path(options.diagnostics))
    retrieval = {}
    for row in read_tsv(Path(options.retrieval)):
        retrieval.setdefault(row.get("query_id", ""), []).append(row)
    matcher = {}
    for row in read_tsv(Path(options.matcher)):
        matcher.setdefault(row.get("query_id", ""), []).append(row)
    gt_times, gt_positions, origin_ecef = load_gt(Path(options.gt))
    recovery = []
    for row in diagnostics:
        stamp = number(row, "timestamp")
        if stamp is None or not recovery_active(row):
            continue
        recovery.append(classify(
            row, retrieval, matcher, interpolate(stamp, gt_times, gt_positions),
            origin_ecef,
            options.tile_radius_m))

    summary = {
        "diagnostics": options.diagnostics, "retrieval": options.retrieval,
        "matcher": options.matcher, "gt": options.gt,
        "tile_radius_m": options.tile_radius_m,
        "recovery_rows": len(recovery),
        "category_counts": dict(Counter(item["category"] for item in recovery)),
        "top1_correct_count": sum(item["retrieval_top1_correct"] for item in recovery),
        "any_candidate_correct_count": sum(
            item["retrieval_any_candidate_correct"] for item in recovery),
        "rows": recovery,
    }
    prefix = Path(options.output_prefix)
    prefix.parent.mkdir(parents=True, exist_ok=True)
    with prefix.with_suffix(".json").open("w", encoding="utf-8") as stream:
        json.dump(summary, stream, ensure_ascii=False, indent=2)
    fields = list(recovery[0].keys()) if recovery else [
        "timestamp", "query_id", "category"]
    with prefix.with_suffix(".tsv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, delimiter="\t")
        writer.writeheader()
        writer.writerows(recovery)
    print("recovery rows: {}".format(len(recovery)))
    print("categories: {}".format(summary["category_counts"]))
    print("top1 correct: {}/{}".format(summary["top1_correct_count"], len(recovery)))
    print("any candidate correct: {}/{}".format(
        summary["any_candidate_correct_count"], len(recovery)))
    print("wrote: {}".format(prefix.with_suffix(".json")))
    print("wrote: {}".format(prefix.with_suffix(".tsv")))


if __name__ == "__main__":
    main()
