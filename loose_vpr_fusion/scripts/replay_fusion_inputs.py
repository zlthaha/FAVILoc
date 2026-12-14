#!/usr/bin/python3
"""Replay only the three fixed input streams consumed by loose_vpr_fusion."""

import argparse
import sys
import time
from pathlib import Path

import rosbag
import rospy
from nav_msgs.msg import Odometry
from vpr_loose_msgs.msg import LooseVprMeasurement, LooseVprQuery


TOPIC_TYPES = {
    "/vins_estimator/odometry": Odometry,
    "/loose_vpr/query": LooseVprQuery,
    "/loose_vpr/measurement": LooseVprMeasurement,
}


def wait_until(target_time):
    while not rospy.is_shutdown():
        remaining = target_time - time.monotonic()
        if remaining <= 0.0:
            return True
        time.sleep(min(remaining, 0.05))
    return False


def wait_for_fusion_subscribers(publishers, timeout_sec):
    deadline = time.monotonic() + timeout_sec
    while not rospy.is_shutdown():
        missing = [
            topic
            for topic, publisher in publishers.items()
            if publisher.get_num_connections() == 0
        ]
        if not missing:
            return
        if time.monotonic() >= deadline:
            raise RuntimeError(
                "Fusion did not subscribe within {:.1f}s: {}".format(
                    timeout_sec, ", ".join(missing)
                )
            )
        time.sleep(0.05)
    raise RuntimeError("ROS shut down while waiting for Fusion subscribers")


def replay(args):
    bag_path = args.bag.expanduser().resolve()
    if not bag_path.is_file():
        raise RuntimeError("input bag does not exist: {}".format(bag_path))

    publishers = {
        topic: rospy.Publisher(
            topic, message_type, queue_size=100, tcp_nodelay=True
        )
        for topic, message_type in TOPIC_TYPES.items()
    }
    wait_for_fusion_subscribers(publishers, args.connection_timeout_sec)
    if not wait_until(time.monotonic() + args.startup_delay_sec):
        return 130

    counts = {topic: 0 for topic in TOPIC_TYPES}
    first_record_time = None
    last_record_time = None
    playback_start = time.monotonic()
    with rosbag.Bag(str(bag_path), "r") as bag:
        for topic, message, record_stamp in bag.read_messages(
            topics=list(TOPIC_TYPES)
        ):
            record_time = record_stamp.to_sec()
            if first_record_time is None:
                first_record_time = record_time
                playback_start = time.monotonic()
            target_time = playback_start + (
                record_time - first_record_time
            ) / args.rate
            if not wait_until(target_time):
                return 130
            publishers[topic].publish(message)
            counts[topic] += 1
            last_record_time = record_time

    if first_record_time is None:
        raise RuntimeError("input bag contains none of the required topics")

    rospy.loginfo(
        "[FusionReplay] published fixed inputs: odometry=%d query=%d measurement=%d, recorded duration=%.3fs, rate=%.3f",
        counts["/vins_estimator/odometry"],
        counts["/loose_vpr/query"],
        counts["/loose_vpr/measurement"],
        last_record_time - first_record_time,
        args.rate,
    )
    rospy.loginfo(
        "[FusionReplay] draining Fusion timers and the final pose-graph solve for %.2fs",
        args.drain_sec,
    )
    if not wait_until(time.monotonic() + args.drain_sec):
        return 130
    return 0


def build_argument_parser():
    parser = argparse.ArgumentParser(
        description=(
            "Publish a validated Fusion input bag in its recorded order using "
            "wall time. This keeps Fusion's 5 ms work timer active at bag end."
        )
    )
    parser.add_argument("--bag", type=Path, required=True)
    parser.add_argument("--rate", type=float, default=1.0)
    parser.add_argument("--startup-delay-sec", type=float, default=1.0)
    parser.add_argument("--drain-sec", type=float, default=3.0)
    parser.add_argument("--connection-timeout-sec", type=float, default=30.0)
    return parser


def main():
    args = build_argument_parser().parse_args(rospy.myargv()[1:])
    if args.rate <= 0.0:
        print("ERROR: --rate must be greater than zero", file=sys.stderr)
        return 2
    if min(
        args.startup_delay_sec,
        args.drain_sec,
        args.connection_timeout_sec,
    ) < 0.0:
        print("ERROR: replay delays must not be negative", file=sys.stderr)
        return 2

    rospy.init_node("fixed_fusion_input_replay", anonymous=False)
    try:
        return replay(args)
    except (OSError, RuntimeError, rosbag.ROSBagException) as exception:
        rospy.logerr("[FusionReplay] %s", exception)
        return 2


if __name__ == "__main__":
    sys.exit(main())
