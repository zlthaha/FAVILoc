#!/usr/bin/python3
"""Compare Fusion outputs produced from one fixed-input replay case."""

import argparse
import hashlib
import math
import re
import sys
from pathlib import Path


OUTPUTS = {
    "public": "fusion_public.txt",
    "internal": "fusion_internal.txt",
    "diagnostics": "fusion_diagnostics.tsv",
}


# Fixed replay equivalence tolerances. Public output should differ only through
# the causal smoothing response to a one-frame background-commit boundary.
PUBLIC_POSITION_RMSE_TOLERANCE_M = 0.005
PUBLIC_POSITION_MAX_TOLERANCE_M = 0.05
PUBLIC_ORIENTATION_RMSE_TOLERANCE_DEG = 0.001
PUBLIC_ORIENTATION_MAX_TOLERANCE_DEG = 0.01

# Internal output intentionally exposes the latest graph state. A background
# solve may therefore become visible one odometry sample earlier or later.
INTERNAL_POSITION_RMSE_TOLERANCE_M = 0.02
INTERNAL_POSITION_MAX_TOLERANCE_M = 1.0
INTERNAL_ORIENTATION_RMSE_TOLERANCE_DEG = 0.005
INTERNAL_ORIENTATION_MAX_TOLERANCE_DEG = 0.5
INTERNAL_TRANSITION_POSITION_THRESHOLD_M = 0.05
INTERNAL_TRANSITION_ORIENTATION_THRESHOLD_DEG = 0.01
INTERNAL_TRANSITION_FRACTION_TOLERANCE = 0.001


DIAGNOSTIC_SEMANTIC_FIELDS = (
    "timestamp",
    "query_id",
    "source",
    "matcher_status",
    "tile_id",
    "prediction_valid",
    "predicted_tile_id",
    "accepted",
    "recovery_required",
    "global_probe_active",
    "global_probe_sample_count",
    "recovery_hint_count",
    "recovery_hint_best_support_count",
    "recovery_output_convergence_active",
    "local_recovery_proposal_valid",
    "local_recovery_model",
    "local_recovery_sample_count",
    "local_recovery_validation_count",
    "local_recovery_contradiction_count",
    "tracking_scale_proposal_valid",
    "tracking_scale_sample_count",
    "tracking_scale_validation_count",
    "tracking_scale_contradiction_count",
    "tracking_scale_commit_valid",
    "routine_graph_mode",
    "tracking_scale_confirmation_sample_count",
    "tracking_scale_confirmation_candidate_support_count",
    "tracking_scale_confirmation_current_support_count",
)


FLOAT_TOKEN = re.compile(
    r"(?<![A-Za-z0-9_])[-+]?(?:\d+\.\d*|\.\d+)(?:[eE][-+]?\d+)?"
)


def sha256_file(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(4 * 1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def load_tum_poses(path):
    poses = {}
    with path.open("r", encoding="utf-8") as stream:
        for line_number, line in enumerate(stream, 1):
            stripped = line.strip()
            if not stripped or stripped.startswith("#"):
                continue
            fields = stripped.split()
            if len(fields) != 8:
                raise ValueError(
                    "{}:{} is not an eight-column TUM pose".format(
                        path, line_number
                    )
                )
            timestamp = fields[0]
            if timestamp in poses:
                raise ValueError(
                    "{} contains duplicate timestamp {}".format(path, timestamp)
                )
            pose = tuple(float(value) for value in fields[1:8])
            quaternion_norm = math.sqrt(sum(value * value for value in pose[3:7]))
            if not math.isfinite(quaternion_norm) or quaternion_norm < 1e-12:
                raise ValueError(
                    "{}:{} contains an invalid quaternion".format(path, line_number)
                )
            poses[timestamp] = pose
    if not poses:
        raise ValueError("trajectory contains no pose: {}".format(path))
    return poses


def trajectory_difference(first_path, second_path):
    first = load_tum_poses(first_path)
    second = load_tum_poses(second_path)
    first_stamps = set(first)
    second_stamps = set(second)
    common = sorted(first_stamps & second_stamps, key=float)
    if not common:
        raise ValueError("replay trajectories have no common timestamp")

    horizontal_squared = []
    spatial_squared = []
    orientation_squared_degrees = []
    horizontal_deltas = []
    orientation_deltas_degrees = []
    for timestamp in common:
        difference = tuple(
            first[timestamp][index] - second[timestamp][index]
            for index in range(3)
        )
        horizontal_squared_delta = difference[0] ** 2 + difference[1] ** 2
        horizontal_squared.append(horizontal_squared_delta)
        spatial_squared.append(sum(value ** 2 for value in difference))

        first_quaternion = first[timestamp][3:7]
        second_quaternion = second[timestamp][3:7]
        first_norm = math.sqrt(sum(value * value for value in first_quaternion))
        second_norm = math.sqrt(sum(value * value for value in second_quaternion))
        quaternion_dot = abs(
            sum(
                first_quaternion[index] * second_quaternion[index]
                for index in range(4)
            ) /
            (first_norm * second_norm)
        )
        quaternion_dot = min(1.0, max(0.0, quaternion_dot))
        orientation_delta_degrees = math.degrees(2.0 * math.acos(quaternion_dot))
        orientation_squared_degrees.append(orientation_delta_degrees ** 2)
        horizontal_deltas.append(math.sqrt(horizontal_squared_delta))
        orientation_deltas_degrees.append(orientation_delta_degrees)

    return {
        "first_count": len(first),
        "second_count": len(second),
        "common_count": len(common),
        "missing_from_first": len(second_stamps - first_stamps),
        "missing_from_second": len(first_stamps - second_stamps),
        "horizontal_rmse_m": math.sqrt(
            sum(horizontal_squared) / len(horizontal_squared)
        ),
        "horizontal_max_m": math.sqrt(max(horizontal_squared)),
        "spatial_rmse_m": math.sqrt(sum(spatial_squared) / len(spatial_squared)),
        "spatial_max_m": math.sqrt(max(spatial_squared)),
        "orientation_rmse_deg": math.sqrt(
            sum(orientation_squared_degrees) / len(orientation_squared_degrees)
        ),
        "orientation_max_deg": max(orientation_deltas_degrees),
        "horizontal_deltas_m": horizontal_deltas,
        "orientation_deltas_deg": orientation_deltas_degrees,
    }


def isolated_transition_summary(difference):
    transition_indices = [
        index
        for index, (position_delta, orientation_delta) in enumerate(
            zip(
                difference["horizontal_deltas_m"],
                difference["orientation_deltas_deg"],
            )
        )
        if position_delta > INTERNAL_TRANSITION_POSITION_THRESHOLD_M
        or orientation_delta > INTERNAL_TRANSITION_ORIENTATION_THRESHOLD_DEG
    ]
    isolated = all(
        current - previous > 1
        for previous, current in zip(transition_indices, transition_indices[1:])
    )
    fraction = (
        float(len(transition_indices)) / difference["common_count"]
        if difference["common_count"]
        else math.inf
    )
    return {
        "count": len(transition_indices),
        "fraction": fraction,
        "isolated": isolated,
    }


def trajectory_equivalent(label, difference):
    complete_support = (
        difference["first_count"] == difference["second_count"]
        and difference["common_count"] == difference["first_count"]
        and difference["missing_from_first"] == 0
        and difference["missing_from_second"] == 0
    )
    if label == "public":
        equivalent = (
            complete_support
            and difference["spatial_rmse_m"] <= PUBLIC_POSITION_RMSE_TOLERANCE_M
            and difference["spatial_max_m"] <= PUBLIC_POSITION_MAX_TOLERANCE_M
            and difference["orientation_rmse_deg"]
            <= PUBLIC_ORIENTATION_RMSE_TOLERANCE_DEG
            and difference["orientation_max_deg"]
            <= PUBLIC_ORIENTATION_MAX_TOLERANCE_DEG
        )
        return equivalent, None

    transitions = isolated_transition_summary(difference)
    equivalent = (
        complete_support
        and difference["spatial_rmse_m"] <= INTERNAL_POSITION_RMSE_TOLERANCE_M
        and difference["spatial_max_m"] <= INTERNAL_POSITION_MAX_TOLERANCE_M
        and difference["orientation_rmse_deg"]
        <= INTERNAL_ORIENTATION_RMSE_TOLERANCE_DEG
        and difference["orientation_max_deg"]
        <= INTERNAL_ORIENTATION_MAX_TOLERANCE_DEG
        and transitions["isolated"]
        and transitions["fraction"] <= INTERNAL_TRANSITION_FRACTION_TOLERANCE
    )
    return equivalent, transitions


def load_diagnostics(path):
    with path.open("r", encoding="utf-8") as stream:
        lines = [line.rstrip("\n") for line in stream if line.strip()]
    if not lines or not lines[0].startswith("#"):
        raise ValueError("diagnostics file has no TSV header: {}".format(path))
    header = lines[0].lstrip("# ").split("\t")
    rows = []
    for line_number, line in enumerate(lines[1:], 2):
        fields = line.split("\t")
        if len(fields) != len(header):
            raise ValueError(
                "{}:{} has {} columns; expected {}".format(
                    path, line_number, len(fields), len(header)
                )
            )
        rows.append(fields)
    return header, rows


def canonical_detail(detail):
    return FLOAT_TOKEN.sub("<float>", detail)


def diagnostics_semantically_equivalent(first_path, second_path):
    first_header, first_rows = load_diagnostics(first_path)
    second_header, second_rows = load_diagnostics(second_path)
    result = {
        "first_count": len(first_rows),
        "second_count": len(second_rows),
        "field_mismatch_count": 0,
        "detail_mismatch_count": 0,
        "first_mismatch": None,
    }
    if len(first_rows) != len(second_rows):
        result["first_mismatch"] = "diagnostics row counts differ"
        return False, result

    first_indices = {name: index for index, name in enumerate(first_header)}
    second_indices = {name: index for index, name in enumerate(second_header)}
    required_fields = list(DIAGNOSTIC_SEMANTIC_FIELDS) + ["detail"]
    missing_fields = [
        name for name in required_fields
        if name not in first_indices or name not in second_indices
    ]
    if missing_fields:
        result["first_mismatch"] = "missing semantic fields: {}".format(
            ", ".join(sorted(set(missing_fields)))
        )
        return False, result

    first_detail_index = first_indices["detail"]
    second_detail_index = second_indices["detail"]
    for row_index, (first_row, second_row) in enumerate(
        zip(first_rows, second_rows), 2
    ):
        differing_fields = [
            name
            for name in DIAGNOSTIC_SEMANTIC_FIELDS
            if first_row[first_indices[name]] != second_row[second_indices[name]]
        ]
        if differing_fields:
            result["field_mismatch_count"] += 1
            if result["first_mismatch"] is None:
                result["first_mismatch"] = "row {} fields {}".format(
                    row_index, ",".join(differing_fields)
                )
        if canonical_detail(first_row[first_detail_index]) != canonical_detail(
            second_row[second_detail_index]
        ):
            result["detail_mismatch_count"] += 1
            if result["first_mismatch"] is None:
                result["first_mismatch"] = "row {} detail event".format(row_index)

    equivalent = (
        result["field_mismatch_count"] == 0
        and result["detail_mismatch_count"] == 0
    )
    return equivalent, result


def checked_run_directory(path):
    path = path.expanduser().resolve()
    if not (path / "COMPLETE").is_file():
        raise ValueError("replay run is not marked COMPLETE: {}".format(path))
    for filename in OUTPUTS.values():
        if not (path / filename).is_file():
            raise ValueError("replay output is missing: {}".format(path / filename))
    return path


def build_argument_parser():
    parser = argparse.ArgumentParser(
        description=(
            "Compare two Fusion runs generated from the same fixed input. "
            "Trajectory deltas quantify an A/B algorithm change. Semantic "
            "equivalence tolerates isolated asynchronous graph-commit boundaries; "
            "exact mode checks byte-level repeatability."
        )
    )
    parser.add_argument("first_run", type=Path)
    parser.add_argument("second_run", type=Path)
    requirement = parser.add_mutually_exclusive_group()
    requirement.add_argument(
        "--require-equivalent",
        action="store_true",
        help=(
            "fail unless timestamps, semantic diagnostics, and trajectories "
            "match the fixed asynchronous-replay tolerances"
        ),
    )
    requirement.add_argument(
        "--require-identical",
        action="store_true",
        help="fail unless every output file is byte-identical",
    )
    return parser


def main():
    args = build_argument_parser().parse_args()
    try:
        first_run = checked_run_directory(args.first_run)
        second_run = checked_run_directory(args.second_run)
        all_identical = True
        all_equivalent = True
        for label in ("public", "internal"):
            first_path = first_run / OUTPUTS[label]
            second_path = second_run / OUTPUTS[label]
            difference = trajectory_difference(first_path, second_path)
            identical = sha256_file(first_path) == sha256_file(second_path)
            equivalent, transitions = trajectory_equivalent(label, difference)
            all_identical = all_identical and identical
            all_equivalent = all_equivalent and equivalent
            print(
                "{}: exact={} equivalent={} samples={}/{} common={} missing={}/{} "
                "horizontal_delta_rmse={:.9f}m max={:.9f}m "
                "spatial_delta_rmse={:.9f}m max={:.9f}m "
                "orientation_delta_rmse={:.9f}deg max={:.9f}deg".format(
                    label,
                    identical,
                    equivalent,
                    difference["first_count"],
                    difference["second_count"],
                    difference["common_count"],
                    difference["missing_from_first"],
                    difference["missing_from_second"],
                    difference["horizontal_rmse_m"],
                    difference["horizontal_max_m"],
                    difference["spatial_rmse_m"],
                    difference["spatial_max_m"],
                    difference["orientation_rmse_deg"],
                    difference["orientation_max_deg"],
                )
            )
            if transitions is not None:
                print(
                    "  internal commit-boundary samples={} fraction={:.6f} "
                    "isolated={}".format(
                        transitions["count"],
                        transitions["fraction"],
                        transitions["isolated"],
                    )
                )

        first_diagnostics = first_run / OUTPUTS["diagnostics"]
        second_diagnostics = second_run / OUTPUTS["diagnostics"]
        diagnostics_identical = sha256_file(
            first_diagnostics
        ) == sha256_file(second_diagnostics)
        diagnostics_equivalent, diagnostic_difference = (
            diagnostics_semantically_equivalent(
                first_diagnostics, second_diagnostics
            )
        )
        all_identical = all_identical and diagnostics_identical
        all_equivalent = all_equivalent and diagnostics_equivalent
        print(
            "diagnostics: exact={} equivalent={} rows={}/{} "
            "semantic_field_mismatches={} detail_event_mismatches={}".format(
                diagnostics_identical,
                diagnostics_equivalent,
                diagnostic_difference["first_count"],
                diagnostic_difference["second_count"],
                diagnostic_difference["field_mismatch_count"],
                diagnostic_difference["detail_mismatch_count"],
            )
        )
        if diagnostic_difference["first_mismatch"] is not None:
            print(
                "  first diagnostics mismatch: {}".format(
                    diagnostic_difference["first_mismatch"]
                )
            )
        print(
            "summary: exact={} equivalent={}".format(
                all_identical, all_equivalent
            )
        )
    except (OSError, ValueError) as exception:
        print("ERROR: {}".format(exception), file=sys.stderr)
        return 2

    if args.require_identical and not all_identical:
        print("ERROR: replay outputs are not byte-identical", file=sys.stderr)
        return 1
    if args.require_equivalent and not all_equivalent:
        print("ERROR: replay outputs are not semantically equivalent", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
