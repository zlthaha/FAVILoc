#!/usr/bin/env python3
"""Replay the fixed Fusion input streams from a ROS 2 bag."""

import argparse
import sys
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from vpr_loose_msgs.msg import LooseVprMeasurement, LooseVprQuery


TOPIC_TYPES = {
    "/vins_estimator/odometry": ("nav_msgs/msg/Odometry", Odometry),
    "/loose_vpr/query": ("vpr_loose_msgs/msg/LooseVprQuery", LooseVprQuery),
    "/loose_vpr/measurement": (
        "vpr_loose_msgs/msg/LooseVprMeasurement",
        LooseVprMeasurement,
    ),
}


def wait_until(node, target_time):
    while rclpy.ok():
        remaining = target_time - time.monotonic()
        if remaining <= 0.0:
            return True
        rclpy.spin_once(node, timeout_sec=min(remaining, 0.05))
    return False


def wait_for_fusion_subscribers(node, publishers, timeout_sec):
    deadline = time.monotonic() + timeout_sec
    while rclpy.ok():
        missing = [
            topic
            for topic, publisher in publishers.items()
            if publisher.get_subscription_count() == 0
        ]
        if not missing:
            return
        if time.monotonic() >= deadline:
            raise RuntimeError(
                "Fusion did not subscribe within {:.1f}s: {}".format(
                    timeout_sec, ", ".join(missing)
                )
            )
        rclpy.spin_once(node, timeout_sec=0.05)
    raise RuntimeError("ROS shut down while waiting for Fusion subscribers")


def replay(node, args):
    bag_path = args.bag.expanduser().resolve()
    if not bag_path.is_dir():
        raise RuntimeError("ROS 2 input bag directory does not exist: {}".format(bag_path))

    publishers = {
        topic: node.create_publisher(message_type, topic, 100)
        for topic, (_, message_type) in TOPIC_TYPES.items()
    }
    wait_for_fusion_subscribers(node, publishers, args.connection_timeout_sec)
    if not wait_until(node, time.monotonic() + args.startup_delay_sec):
        return 130

    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id=args.storage_id),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    available = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    for topic, (expected_type, _) in TOPIC_TYPES.items():
        if topic not in available:
            continue
        if available[topic] != expected_type:
            raise RuntimeError(
                "topic {} has type {}, expected {}".format(
                    topic, available[topic], expected_type
                )
            )

    counts = {topic: 0 for topic in TOPIC_TYPES}
    first_record_time = None
    last_record_time = None
    playback_start = time.monotonic()
    while reader.has_next():
        topic, serialized_message, record_time = reader.read_next()
        if topic not in TOPIC_TYPES:
            continue
        if first_record_time is None:
            first_record_time = record_time
            playback_start = time.monotonic()
        target_time = playback_start + (
            (record_time - first_record_time) * 1.0e-9 / args.rate
        )
        if not wait_until(node, target_time):
            return 130
        _, message_type = TOPIC_TYPES[topic]
        publishers[topic].publish(deserialize_message(serialized_message, message_type))
        counts[topic] += 1
        last_record_time = record_time

    if first_record_time is None:
        raise RuntimeError("input bag contains none of the required topics")

    node.get_logger().info(
        "[FusionReplay] published inputs: odometry={} query={} measurement={}, "
        "recorded duration={:.3f}s, rate={:.3f}".format(
            counts["/vins_estimator/odometry"],
            counts["/loose_vpr/query"],
            counts["/loose_vpr/measurement"],
            (last_record_time - first_record_time) * 1.0e-9,
            args.rate,
        )
    )
    node.get_logger().info(
        "[FusionReplay] draining Fusion timers and the final pose-graph solve for {:.2f}s".format(
            args.drain_sec
        )
    )
    return 0 if wait_until(node, time.monotonic() + args.drain_sec) else 130


def build_argument_parser():
    parser = argparse.ArgumentParser(
        description=(
            "Replay a ROS 2 Fusion input bag in recorded order using wall time. "
            "This keeps Fusion's work timer active while the final measurement is drained."
        )
    )
    parser.add_argument("--bag", type=Path, required=True)
    parser.add_argument("--storage-id", default="sqlite3")
    parser.add_argument("--rate", type=float, default=1.0)
    parser.add_argument("--startup-delay-sec", type=float, default=1.0)
    parser.add_argument("--drain-sec", type=float, default=3.0)
    parser.add_argument("--connection-timeout-sec", type=float, default=30.0)
    return parser


def main():
    args = build_argument_parser().parse_args()
    if args.rate <= 0.0:
        print("ERROR: --rate must be greater than zero", file=sys.stderr)
        return 2
    if min(args.startup_delay_sec, args.drain_sec, args.connection_timeout_sec) < 0.0:
        print("ERROR: replay delays must not be negative", file=sys.stderr)
        return 2

    rclpy.init()
    node = rclpy.create_node("fixed_fusion_input_replay")
    try:
        return replay(node, args)
    except (OSError, RuntimeError) as exception:
        node.get_logger().error("[FusionReplay] {}".format(exception))
        return 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
