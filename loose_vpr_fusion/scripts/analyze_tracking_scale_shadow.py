#!/usr/bin/env python3
"""Summarize diagnostic-only bounded tracking-scale estimates."""

import argparse
import csv
import math
from pathlib import Path


PREFIX = "tracking_scale_local_shadow_"
REQUIRED_FIELDS = (
    "timestamp",
    "query_id",
    "vio_translation_scale",
    "quality_evidence_evaluated",
    "quality_evidence_pass",
    PREFIX + "evaluated",
    PREFIX + "valid",
    PREFIX + "sample_count",
    PREFIX + "unique_tile_count",
    PREFIX + "scale",
    PREFIX + "raw_scale",
    PREFIX + "posterior_sigma",
    PREFIX + "baseline_m",
    PREFIX + "path_length_m",
    PREFIX + "time_span_sec",
    PREFIX + "rmse_m",
    PREFIX + "maximum_path_length_m",
    PREFIX + "source_baseline_m",
    PREFIX + "source_path_length_m",
    PREFIX + "vs_source_drift_m",
)


def load_rows(path):
    with path.open("r", encoding="utf-8") as stream:
        header_line = stream.readline()
        if not header_line.startswith("#"):
            raise ValueError("diagnostics file has no TSV header: {}".format(path))
        header = header_line.lstrip("# ").rstrip("\n").split("\t")
        missing = [name for name in REQUIRED_FIELDS if name not in header]
        if missing:
            raise ValueError(
                "diagnostics lacks tracking-scale shadow fields: {}".format(
                    ", ".join(missing)
                )
            )
        return list(csv.DictReader(stream, fieldnames=header, delimiter="\t"))


def number(row, key):
    try:
        value = float(row.get(key, "nan"))
    except (TypeError, ValueError):
        return math.nan
    return value if math.isfinite(value) else math.nan


def percentile(values, fraction):
    ordered = sorted(value for value in values if math.isfinite(value))
    if not ordered:
        return math.nan
    position = fraction * (len(ordered) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return ordered[lower]
    weight = position - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


def format_value(value, precision=4):
    return "nan" if not math.isfinite(value) else ("{:.%df}" % precision).format(value)


def metric(rows, key):
    return [number(row, key) for row in rows]


def finite_max(values):
    finite = [value for value in values if math.isfinite(value)]
    return max(finite) if finite else math.nan


def maximum_timestamp_gap(rows):
    stamps = sorted(number(row, "timestamp") for row in rows)
    stamps = [stamp for stamp in stamps if math.isfinite(stamp)]
    if len(stamps) < 2:
        return math.nan
    return max(second - first for first, second in zip(stamps, stamps[1:]))


def print_distribution(label, values, precision=3):
    finite = [value for value in values if math.isfinite(value)]
    if not finite:
        print("{}: no finite values".format(label))
        return
    print(
        "{}: count={} median={} p10={} p90={} p95={} min={} max={}".format(
            label,
            len(finite),
            format_value(percentile(finite, 0.50), precision),
            format_value(percentile(finite, 0.10), precision),
            format_value(percentile(finite, 0.90), precision),
            format_value(percentile(finite, 0.95), precision),
            format_value(min(finite), precision),
            format_value(max(finite), precision),
        )
    )


def print_segments(rows, segment_sec, origin):
    if not rows or segment_sec <= 0.0:
        return
    grouped = {}
    for row in rows:
        elapsed = number(row, "timestamp") - origin
        index = max(0, int(math.floor(elapsed / segment_sec)))
        grouped.setdefault(index, []).append(row)

    print("segments (relative to first diagnostics row):")
    for index in sorted(grouped):
        group = grouped[index]
        valid = [row for row in group if row[PREFIX + "valid"] == "1"]
        weak = [
            row for row in group
            if row["quality_evidence_evaluated"] == "1"
            and row["quality_evidence_pass"] != "1"
        ]
        weak_valid = [row for row in weak if row[PREFIX + "valid"] == "1"]
        local_scales = metric(valid, PREFIX + "scale")
        active_scales = metric(group, "vio_translation_scale")
        elapsed = sorted(
            number(row, "timestamp") - origin for row in group
            if math.isfinite(number(row, "timestamp"))
        )
        print(
            "  {:.0f}-{:.0f}s evaluated={} valid={} weak={}/{} "
            "local_scale_median={} "
            "local_scale_p10/p90={}/{} active_scale_median={} "
            "coverage={}-{}s max_gap_sec={} source_path_max={}m "
            "bounded_path_max={}m".format(
                index * segment_sec,
                (index + 1) * segment_sec,
                len(group),
                len(valid),
                len(weak_valid),
                len(weak),
                format_value(percentile(local_scales, 0.50)),
                format_value(percentile(local_scales, 0.10)),
                format_value(percentile(local_scales, 0.90)),
                format_value(percentile(active_scales, 0.50)),
                format_value(min(elapsed) if elapsed else math.nan, 1),
                format_value(max(elapsed) if elapsed else math.nan, 1),
                format_value(maximum_timestamp_gap(group), 1),
                format_value(finite_max(
                    metric(group, PREFIX + "source_path_length_m"))),
                format_value(finite_max(
                    metric(group, PREFIX + "path_length_m"))),
            )
        )


def print_top(rows, key, count):
    ranked = sorted(
        (row for row in rows if math.isfinite(number(row, key))),
        key=lambda row: number(row, key),
        reverse=True,
    )[:count]
    print("largest {}:".format(key))
    for row in ranked:
        print(
            "  query={} t={} value={} local_scale={} raw={} active={} "
            "baseline={}m path={}/{}m rmse={}m".format(
                row["query_id"],
                format_value(number(row, "timestamp"), 3),
                format_value(number(row, key), 3),
                format_value(number(row, PREFIX + "scale")),
                format_value(number(row, PREFIX + "raw_scale")),
                format_value(number(row, "vio_translation_scale")),
                format_value(number(row, PREFIX + "baseline_m"), 2),
                format_value(number(row, PREFIX + "path_length_m"), 2),
                format_value(number(row, PREFIX + "source_path_length_m"), 2),
                format_value(number(row, PREFIX + "rmse_m"), 2),
            )
        )


def print_queries(rows, query_ids):
    selected = {int(query_id) for query_id in query_ids}
    if not selected:
        return
    print("selected queries:")
    by_query = {int(row["query_id"]): row for row in rows}
    for query_id in sorted(selected):
        row = by_query.get(query_id)
        if row is None:
            print("  query={}: not evaluated".format(query_id))
            continue
        print(
            "  query={} valid={} local_scale={} raw={} active={} sigma={} "
            "samples={} tiles={} baseline={}m path={}/{}m time={}s "
            "source_baseline={}m drift={}m rmse={}m".format(
                query_id,
                row[PREFIX + "valid"],
                format_value(number(row, PREFIX + "scale")),
                format_value(number(row, PREFIX + "raw_scale")),
                format_value(number(row, "vio_translation_scale")),
                format_value(number(row, PREFIX + "posterior_sigma")),
                row[PREFIX + "sample_count"],
                row[PREFIX + "unique_tile_count"],
                format_value(number(row, PREFIX + "baseline_m"), 2),
                format_value(number(row, PREFIX + "path_length_m"), 2),
                format_value(number(row, PREFIX + "source_path_length_m"), 2),
                format_value(number(row, PREFIX + "time_span_sec"), 2),
                format_value(number(row, PREFIX + "source_baseline_m"), 2),
                format_value(number(row, PREFIX + "vs_source_drift_m"), 2),
                format_value(number(row, PREFIX + "rmse_m"), 2),
            )
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--diagnostics", required=True, type=Path)
    parser.add_argument("--segment-sec", type=float, default=200.0)
    parser.add_argument("--top", type=int, default=10)
    parser.add_argument("--query", type=int, action="append", default=[])
    args = parser.parse_args()

    rows = load_rows(args.diagnostics)
    evaluated = [row for row in rows if row[PREFIX + "evaluated"] == "1"]
    valid = [row for row in evaluated if row[PREFIX + "valid"] == "1"]
    weak_evaluated = [
        row for row in evaluated
        if row["quality_evidence_evaluated"] == "1"
        and row["quality_evidence_pass"] != "1"
    ]
    weak_valid = [
        row for row in weak_evaluated if row[PREFIX + "valid"] == "1"
    ]
    print("diagnostics: {}".format(args.diagnostics))
    print("rows: {}".format(len(rows)))
    print("shadow evaluated: {}".format(len(evaluated)))
    print("shadow valid: {}".format(len(valid)))
    print(
        "weak-evidence shadow evaluated/valid: {}/{}".format(
            len(weak_evaluated), len(weak_valid)
        )
    )
    if not evaluated:
        return

    maximum_path = metric(evaluated, PREFIX + "maximum_path_length_m")
    source_path = metric(evaluated, PREFIX + "source_path_length_m")
    bounded_path = metric(evaluated, PREFIX + "path_length_m")
    over_limit = sum(
        math.isfinite(source) and math.isfinite(limit) and source > limit + 1e-9
        for source, limit in zip(source_path, maximum_path)
    )
    print("source windows over bound: {}".format(over_limit))
    print(
        "maximum shadow evaluation gap sec: {}".format(
            format_value(maximum_timestamp_gap(evaluated), 3)
        )
    )
    print_distribution("source path length m", source_path)
    print_distribution("bounded path length m", bounded_path)
    print_distribution("bounded baseline m", metric(valid, PREFIX + "baseline_m"))
    print_distribution("bounded posterior scale", metric(valid, PREFIX + "scale"), 4)
    print_distribution("bounded raw scale", metric(valid, PREFIX + "raw_scale"), 4)
    print_distribution("bounded RMSE m", metric(valid, PREFIX + "rmse_m"))
    print_distribution(
        "bounded-vs-source drift m",
        metric(valid, PREFIX + "vs_source_drift_m"),
    )
    origin = min(number(row, "timestamp") for row in rows)
    print_segments(evaluated, args.segment_sec, origin)
    print_queries(evaluated, args.query)
    if args.top > 0:
        print_top(evaluated, PREFIX + "source_path_length_m", args.top)
        print_top(valid, PREFIX + "vs_source_drift_m", args.top)


if __name__ == "__main__":
    main()
