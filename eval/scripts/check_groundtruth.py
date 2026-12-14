#!/usr/bin/env python3
"""Validate the versioned ground-truth index and trajectory files."""

import argparse
from pathlib import Path

import yaml


def check_trajectory(path):
    timestamps = []
    rows = 0
    with path.open("r", encoding="utf-8") as stream:
        for line_number, line in enumerate(stream, 1):
            fields = line.split()
            if not fields or fields[0].startswith("#"):
                continue
            if len(fields) < 8:
                raise ValueError("{}:{} has {} columns; expected at least 8".format(
                    path, line_number, len(fields)))
            try:
                values = [float(value) for value in fields[:8]]
            except ValueError as error:
                raise ValueError("{}:{} is not numeric".format(path, line_number)) from error
            if not all(value == value and abs(value) != float("inf") for value in values):
                raise ValueError("{}:{} contains a non-finite value".format(path, line_number))
            timestamps.append(values[0])
            rows += 1
    if rows < 2:
        raise ValueError("{} contains fewer than two poses".format(path))
    # AerialVL TD01 contains repeated timestamps from the source exporter. The
    # formal evaluator sorts and deduplicates them, so reject only backwards
    # time jumps and report duplicates as a reproducible input characteristic.
    if any(right < left for left, right in zip(timestamps, timestamps[1:])):
        raise ValueError("{} timestamps are not nondecreasing".format(path))
    if max(abs(value) for value in timestamps) < 1.0e8:
        raise ValueError("{} timestamps do not look like Unix seconds".format(path))
    duplicates = sum(right == left for left, right in zip(timestamps, timestamps[1:]))
    return rows, duplicates


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--index", type=Path,
                        default=Path(__file__).resolve().parents[1] / "datasets.yaml")
    args = parser.parse_args()
    index_path = args.index.resolve()
    index = yaml.safe_load(index_path.read_text(encoding="utf-8"))
    if index.get("schema_version") != 1:
        raise ValueError("unsupported ground-truth index schema")
    if index.get("coordinate_frame") != "ecef":
        raise ValueError("ground-truth files must declare ECEF coordinates")
    sequence_count = 0
    for dataset, entry in index.get("datasets", {}).items():
        for sequence, relative_path in entry.get("sequences", {}).items():
            path = (index_path.parent / relative_path).resolve()
            if index_path.parent not in path.parents:
                raise ValueError("ground-truth path escapes eval directory: {}".format(path))
            if not path.is_file():
                raise FileNotFoundError(path)
            rows, duplicates = check_trajectory(path)
            suffix = " ({} duplicate timestamps)".format(duplicates) if duplicates else ""
            print("{} / {}: {} poses{} ({})".format(
                dataset, sequence, rows, suffix, path))
            sequence_count += 1
    if sequence_count == 0:
        raise ValueError("ground-truth index has no sequences")
    print("Validated {} ground-truth trajectories.".format(sequence_count))


if __name__ == "__main__":
    main()
