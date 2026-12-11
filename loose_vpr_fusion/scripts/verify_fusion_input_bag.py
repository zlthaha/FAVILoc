#!/usr/bin/python3
"""Validate and fingerprint the fixed ROS inputs consumed by Fusion."""

import argparse
import datetime
import hashlib
import json
import os
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
import yaml
from nav_msgs.msg import Odometry
from vpr_loose_msgs.msg import LooseVprMeasurement, LooseVprQuery


TOPIC_TYPES = {
    "/vins_estimator/odometry": "nav_msgs/msg/Odometry",
    "/loose_vpr/query": "vpr_loose_msgs/msg/LooseVprQuery",
    "/loose_vpr/measurement": "vpr_loose_msgs/msg/LooseVprMeasurement",
}
TOPIC_CLASSES = {
    "/vins_estimator/odometry": Odometry,
    "/loose_vpr/query": LooseVprQuery,
    "/loose_vpr/measurement": LooseVprMeasurement,
}
CONFIG_TOPICS = {
    "vio_odom_topic": "/vins_estimator/odometry",
    "query_topic": "/loose_vpr/query",
    "measurement_topic": "/loose_vpr/measurement",
}
MANIFEST_SCHEMA_VERSION = 2


def stamp_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def seconds(nanoseconds):
    return nanoseconds / 1.0e9


def sha256_file(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(4 * 1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def fingerprint_bag(path):
    files = sorted(item for item in path.rglob("*") if item.is_file())
    if not files:
        raise ValueError("ROS 2 input bag contains no files: {}".format(path))
    digest = hashlib.sha256()
    size_bytes = 0
    for item in files:
        relative = item.relative_to(path).as_posix().encode("utf-8")
        digest.update(relative + b"\0")
        with item.open("rb") as stream:
            for block in iter(lambda: stream.read(4 * 1024 * 1024), b""):
                size_bytes += len(block)
                digest.update(block)
    return size_bytes, digest.hexdigest()


def current_source_commit():
    roots = [Path.cwd(), *Path(__file__).resolve().parents]
    seen = set()
    for root in roots:
        if root in seen:
            continue
        seen.add(root)
        try:
            return subprocess.check_output(
                ["git", "-C", str(root), "rev-parse", "HEAD"],
                stderr=subprocess.DEVNULL,
                text=True,
            ).strip()
        except (OSError, subprocess.CalledProcessError):
            pass
    return os.environ.get("VINS_VPR_SOURCE_COMMIT", "unknown")


def dependency_fingerprint(config_path, errors):
    if config_path is None:
        return None, None, None
    config_path = config_path.resolve()
    if not config_path.is_file():
        errors.append("Fusion config does not exist: {}".format(config_path))
        return None, None, None
    try:
        with config_path.open("r", encoding="utf-8") as stream:
            config = yaml.safe_load(stream) or {}
    except (OSError, yaml.YAMLError) as exception:
        errors.append("cannot read Fusion config: {}".format(exception))
        return None, None, None
    if not isinstance(config, dict):
        errors.append("Fusion config root must be a YAML mapping")
        return None, None, None

    for parameter, expected_topic in CONFIG_TOPICS.items():
        actual_topic = str(config.get(parameter, expected_topic))
        if actual_topic != expected_topic:
            errors.append(
                "config {}={} does not match the fixed replay topic {}".format(
                    parameter, actual_topic, expected_topic
                )
            )

    config_report = {
        "path": str(config_path),
        "sha256": sha256_file(config_path),
    }
    ground_truth_report = None
    ground_truth = str(config.get("gt_file_path", "") or "").strip()
    if ground_truth:
        ground_truth_path = Path(ground_truth).expanduser().resolve()
        if not ground_truth_path.is_file():
            errors.append(
                "configured ground-truth dependency does not exist: {}".format(
                    ground_truth_path
                )
            )
        else:
            ground_truth_report = {
                "path": str(ground_truth_path),
                "sha256": sha256_file(ground_truth_path),
            }
    return config_report, ground_truth_report, config


def update_topic_stats(stats, record_stamp, header_stamp):
    record = int(record_stamp)
    header = stamp_ns(header_stamp)
    stats["count"] += 1
    if stats["first_record_ns"] is None:
        stats["first_record_ns"] = record
        stats["first_header_ns"] = header
    stats["last_record_ns"] = record
    stats["last_header_ns"] = header


def report_topic(stats, message_type):
    return {
        "type": message_type,
        "count": stats["count"],
        "first_record_time": seconds(stats["first_record_ns"]),
        "last_record_time": seconds(stats["last_record_ns"]),
        "first_header_time": seconds(stats["first_header_ns"]),
        "last_header_time": seconds(stats["last_header_ns"]),
    }


def iter_bag_messages(reader, available):
    record_index = 0
    while reader.has_next():
        topic, serialized_message, record_stamp = reader.read_next()
        if topic not in TOPIC_TYPES or available.get(topic) != TOPIC_TYPES[topic]:
            continue
        message = deserialize_message(serialized_message, TOPIC_CLASSES[topic])
        yield record_index, topic, message, record_stamp
        record_index += 1


def validate_bag(bag_path, config_path):
    errors = []
    warnings = []
    bag_path = bag_path.resolve()
    if not bag_path.is_dir():
        raise ValueError("input bag does not exist: {}".format(bag_path))

    config_report, ground_truth_report, config = dependency_fingerprint(
        config_path, errors
    )
    topic_stats = {
        topic: {
            "count": 0,
            "first_record_ns": None,
            "last_record_ns": None,
            "first_header_ns": None,
            "last_header_ns": None,
        }
        for topic in TOPIC_TYPES
    }
    odometry_indices = defaultdict(list)
    query_by_key = {}
    measurements = []
    measurement_keys = set()
    query_contract_versions = set()
    measurement_contract_versions = set()
    query_frames = set()
    odometry_frames = set()
    last_epoch = None
    last_query_id = {}
    last_query_stamp = {}

    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id="sqlite3"),
        ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr",
        ),
    )
    available = {
        topic.name: topic.type for topic in reader.get_all_topics_and_types()
    }
    for topic, expected_type in TOPIC_TYPES.items():
        actual_type = available.get(topic)
        if actual_type is None:
            errors.append("required topic is absent: {}".format(topic))
        elif actual_type != expected_type:
            errors.append(
                "{} has type {}, expected {}".format(
                    topic, actual_type, expected_type
                )
            )

    for record_index, topic, message, record_stamp in iter_bag_messages(
        reader, available
    ):
        if not hasattr(message, "header"):
            errors.append("{} message has no header".format(topic))
            continue
        update_topic_stats(topic_stats[topic], record_stamp, message.header.stamp)
        header = stamp_ns(message.header.stamp)

        if topic == "/vins_estimator/odometry":
            odometry_indices[header].append(record_index)
            odometry_frames.add(message.header.frame_id)
            continue

        key = (int(message.vio_epoch), int(message.query_id))
        if topic == "/loose_vpr/query":
            query_contract_versions.add(int(message.contract_version))
            query_frames.add(message.header.frame_id)
            if message.contract_version != LooseVprQuery.CONTRACT_VERSION:
                errors.append(
                    "Query epoch={} query_id={} uses contract {}, current contract is {}".format(
                        key[0],
                        key[1],
                        message.contract_version,
                        LooseVprQuery.CONTRACT_VERSION,
                    )
                )
            if key in query_by_key:
                errors.append(
                    "duplicate Query key epoch={} query_id={}".format(*key)
                )
                continue
            if last_epoch is not None and key[0] < last_epoch:
                errors.append(
                    "Query epoch moved backwards: {} after {}".format(
                        key[0], last_epoch
                    )
                )
            last_epoch = key[0]
            if key[0] in last_query_id and key[1] <= last_query_id[key[0]]:
                errors.append(
                    "Query IDs are not strictly increasing in epoch {}: {} after {}".format(
                        key[0], key[1], last_query_id[key[0]]
                    )
                )
            if (
                key[0] in last_query_stamp
                and header <= last_query_stamp[key[0]]
            ):
                errors.append(
                    "Query header timestamps are not strictly increasing in epoch {}".format(
                        key[0]
                    )
                )
            last_query_id[key[0]] = key[1]
            last_query_stamp[key[0]] = header
            query_by_key[key] = {
                "stamp_ns": header,
                "record_index": record_index,
                "contract_version": int(message.contract_version),
            }
            continue

        measurement_contract_versions.add(int(message.contract_version))
        if (
            message.contract_version
            != LooseVprMeasurement.CONTRACT_VERSION
        ):
            errors.append(
                "Measurement epoch={} query_id={} uses contract {}, current contract is {}".format(
                    key[0],
                    key[1],
                    message.contract_version,
                    LooseVprMeasurement.CONTRACT_VERSION,
                )
            )
        if key in measurement_keys:
            errors.append(
                "duplicate Measurement key epoch={} query_id={}".format(*key)
            )
        measurement_keys.add(key)
        measurements.append(
            {
                "key": key,
                "stamp_ns": header,
                "record_index": record_index,
                "contract_version": int(message.contract_version),
            }
        )

    for topic, stats in topic_stats.items():
        if stats["count"] <= 0:
            errors.append("required topic is empty: {}".format(topic))
            continue
        if stats["last_record_ns"] < stats["first_record_ns"]:
            errors.append("record time moved backwards on {}".format(topic))

    for key, query in query_by_key.items():
        indices = odometry_indices.get(query["stamp_ns"], [])
        if not indices:
            errors.append(
                "Query epoch={} query_id={} has no exact-timestamp odometry".format(
                    *key
                )
            )

    if config is not None:
        expected_vins_frame = str(config.get("vins_frame", "world"))
        if odometry_frames != {expected_vins_frame}:
            errors.append(
                "odometry frame set {} does not equal configured vins_frame '{}'".format(
                    sorted(odometry_frames), expected_vins_frame
                )
            )
        if query_frames != {expected_vins_frame}:
            errors.append(
                "Query frame set {} does not equal configured vins_frame '{}'".format(
                    sorted(query_frames), expected_vins_frame
                )
            )

    associated_measurements = 0
    for measurement in measurements:
        key = measurement["key"]
        query = query_by_key.get(key)
        if query is None:
            errors.append(
                "Measurement epoch={} query_id={} has no recorded Query".format(*key)
            )
            continue
        associated_measurements += 1
        if measurement["stamp_ns"] != query["stamp_ns"]:
            errors.append(
                "Measurement epoch={} query_id={} does not preserve the Query timestamp".format(
                    *key
                )
            )
        if measurement["contract_version"] != query["contract_version"]:
            errors.append(
                "Measurement epoch={} query_id={} contract differs from Query".format(
                    *key
                )
            )
        if measurement["record_index"] <= query["record_index"]:
            errors.append(
                "Measurement epoch={} query_id={} was recorded before its Query".format(
                    *key
                )
            )
        indices = odometry_indices.get(measurement["stamp_ns"], [])
        if not any(index < measurement["record_index"] for index in indices):
            errors.append(
                "Measurement epoch={} query_id={} has no preceding exact-timestamp odometry".format(
                    *key
                )
            )

    queries_without_measurement = len(query_by_key) - associated_measurements
    if queries_without_measurement > 0:
        warnings.append(
            "{} Queries have no Measurement; replay is still deterministic but Matcher coverage is incomplete".format(
                queries_without_measurement
            )
        )
    if len(query_contract_versions) != 1:
        errors.append(
            "Query contract_version is not constant: {}".format(
                sorted(query_contract_versions)
            )
        )
    if len(measurement_contract_versions) != 1:
        errors.append(
            "Measurement contract_version is not constant: {}".format(
                sorted(measurement_contract_versions)
            )
        )
    if (
        query_contract_versions
        and measurement_contract_versions
        and query_contract_versions != measurement_contract_versions
    ):
        errors.append("Query and Measurement contract versions differ")

    bag_size_bytes, bag_sha256 = fingerprint_bag(bag_path)
    report = {
        "schema_version": MANIFEST_SCHEMA_VERSION,
        "created_utc": datetime.datetime.now(
            datetime.timezone.utc
        ).isoformat(),
        "recording_source_git_commit": current_source_commit(),
        "bag": {
            "format": "rosbag2",
            "storage_id": "sqlite3",
            "path": str(bag_path),
            "size_bytes": bag_size_bytes,
            "sha256": bag_sha256,
        },
        "fusion_config": config_report,
        "ground_truth_dependency": ground_truth_report,
        "topics": {
            topic: report_topic(topic_stats[topic], TOPIC_TYPES[topic])
            for topic in TOPIC_TYPES
            if topic_stats[topic]["count"] > 0
        },
        "associations": {
            "epochs": sorted({key[0] for key in query_by_key}),
            "query_count": len(query_by_key),
            "measurement_count": len(measurements),
            "associated_measurement_count": associated_measurements,
            "queries_without_measurement": queries_without_measurement,
            "exact_odometry_stamp_count": len(odometry_indices),
            "query_contract_versions": sorted(query_contract_versions),
            "measurement_contract_versions": sorted(
                measurement_contract_versions
            ),
            "odometry_frames": sorted(odometry_frames),
            "query_frames": sorted(query_frames),
        },
        "warnings": warnings,
    }
    return report, errors


def compare_reference(report, reference_path):
    try:
        with reference_path.open("r", encoding="utf-8") as stream:
            reference = json.load(stream)
        if reference["schema_version"] != MANIFEST_SCHEMA_VERSION:
            raise ValueError(
                "reference manifest schema {} is unsupported; ROS 2 input bags "
                "require schema {} and a regenerated manifest".format(
                    reference["schema_version"], MANIFEST_SCHEMA_VERSION
                )
            )
        expected_bag_sha = reference["bag"]["sha256"]
    except (KeyError, TypeError) as exception:
        raise ValueError(
            "reference manifest has an incompatible schema: {}".format(exception)
        ) from exception
    mismatches = []
    comparisons = (
        ("bag.format", report["bag"]["format"], reference["bag"].get("format")),
        (
            "bag.storage_id",
            report["bag"]["storage_id"],
            reference["bag"].get("storage_id"),
        ),
        ("bag.sha256", report["bag"]["sha256"], expected_bag_sha),
        (
            "fusion_config.sha256",
            None if report["fusion_config"] is None else report["fusion_config"]["sha256"],
            None
            if reference.get("fusion_config") is None
            else reference["fusion_config"]["sha256"],
        ),
        (
            "ground_truth_dependency.sha256",
            None
            if report["ground_truth_dependency"] is None
            else report["ground_truth_dependency"]["sha256"],
            None
            if reference.get("ground_truth_dependency") is None
            else reference["ground_truth_dependency"]["sha256"],
        ),
    )
    for name, actual, expected in comparisons:
        if actual != expected:
            mismatches.append(
                "{} changed: expected {}, got {}".format(name, expected, actual)
            )
    return mismatches


def build_argument_parser():
    parser = argparse.ArgumentParser(
        description=(
            "Validate exact odometry/Query/Measurement associations and create "
            "a reproducibility manifest for a Fusion input bag."
        )
    )
    parser.add_argument("bag", type=Path)
    parser.add_argument("--config", type=Path)
    parser.add_argument("--write-manifest", type=Path)
    parser.add_argument("--check-manifest", type=Path)
    parser.add_argument(
        "--force", action="store_true", help="overwrite --write-manifest"
    )
    return parser


def main():
    args = build_argument_parser().parse_args()
    try:
        report, errors = validate_bag(args.bag, args.config)
        if args.check_manifest is not None:
            errors.extend(compare_reference(report, args.check_manifest.resolve()))
    except (OSError, ValueError, RuntimeError, json.JSONDecodeError) as exception:
        print("ERROR: {}".format(exception), file=sys.stderr)
        return 2

    for warning in report["warnings"]:
        print("WARNING: {}".format(warning))
    if errors:
        for error in errors:
            print("ERROR: {}".format(error), file=sys.stderr)
        return 2

    if args.write_manifest is not None:
        manifest = args.write_manifest.resolve()
        manifest.parent.mkdir(parents=True, exist_ok=True)
        mode = "w" if args.force else "x"
        try:
            with manifest.open(mode, encoding="utf-8") as stream:
                json.dump(report, stream, indent=2, sort_keys=True)
                stream.write("\n")
        except FileExistsError:
            print(
                "ERROR: manifest already exists (use --force): {}".format(manifest),
                file=sys.stderr,
            )
            return 2
        print("Wrote manifest: {}".format(manifest))

    association = report["associations"]
    print(
        "Fusion input bag valid: odometry={} queries={} measurements={} epochs={}".format(
            report["topics"]["/vins_estimator/odometry"]["count"],
            association["query_count"],
            association["measurement_count"],
            association["epochs"],
        )
    )
    print("Bag SHA256: {}".format(report["bag"]["sha256"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
