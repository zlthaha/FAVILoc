#!/usr/bin/env python3
"""Summarize independent FAVILoc worker timings; never sum asynchronous stages."""

import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path


def percentile(sorted_values, probability):
    index = (len(sorted_values) - 1) * probability
    lo, hi = math.floor(index), math.ceil(index)
    return sorted_values[lo] + (sorted_values[hi] - sorted_values[lo]) * (index - lo)


def summarize(directory):
    groups = defaultdict(list)
    for path in sorted(directory.glob("timing_*.csv")):
        worker = path.stem[len("timing_"):]
        with path.open(newline="", encoding="utf-8") as stream:
            rows = csv.DictReader(stream)
            if rows.fieldnames != ["timestamp", "mode", "seconds"]:
                raise ValueError(f"{path}: unexpected timing header")
            for row in rows:
                try:
                    seconds = float(row["seconds"])
                    if not math.isfinite(seconds) or seconds < 0 or not row["mode"]:
                        raise ValueError
                except (ValueError, TypeError) as error:
                    raise ValueError(f"{path}:{rows.line_num}: invalid timing row") from error
                groups[worker, row["mode"]].append(seconds * 1000)
    if not groups:
        raise ValueError("No timing samples. Run with record_timing:=true first.")
    for (worker, mode), values in sorted(groups.items()):
        values.sort()
        yield worker, mode, len(values), percentile(values, 0.5), percentile(values, 0.95)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    args = parser.parse_args()
    try:
        rows = list(summarize(args.run_dir))
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(f"{'worker':12} {'mode':28} {'n':>8} {'median_ms':>12} {'p95_ms':>12}")
    for worker, mode, count, median, p95 in rows:
        print(f"{worker:12} {mode:28} {count:8d} {median:12.3f} {p95:12.3f}")


if __name__ == "__main__":
    main()
