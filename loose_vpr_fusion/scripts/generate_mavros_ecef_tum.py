#!/usr/bin/env python3
"""Generate ECEF-TUM ground truth from MAVROS NavSatFix and IMU poses."""

import argparse
import bisect
import math
from pathlib import Path

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from sensor_msgs.msg import Imu, NavSatFix


WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)


def lla_to_ecef(latitude_deg, longitude_deg, height_m):
    lat = math.radians(latitude_deg)
    lon = math.radians(longitude_deg)
    sin_lat = math.sin(lat)
    cos_lat = math.cos(lat)
    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    return (
        (n + height_m) * cos_lat * math.cos(lon),
        (n + height_m) * cos_lat * math.sin(lon),
        (n * (1.0 - WGS84_E2) + height_m) * sin_lat,
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--bag", required=True, type=Path)
    parser.add_argument("--storage-id", default="sqlite3")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--gnss-topic", default="/mavros/global_position/global")
    parser.add_argument("--imu-topic", default="/imu/data")
    parser.add_argument("--max-imu-dt", type=float, default=0.05)
    args = parser.parse_args()

    gnss = []
    imu = []
    if not args.bag.is_dir():
        raise FileNotFoundError("ROS 2 bag directory does not exist: {}".format(args.bag))
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(args.bag.resolve()), storage_id=args.storage_id),
        ConverterOptions(
            input_serialization_format="cdr",
            output_serialization_format="cdr",
        ),
    )
    available = {
        topic.name: topic.type for topic in reader.get_all_topics_and_types()
    }
    message_types = {
        args.gnss_topic: ("sensor_msgs/msg/NavSatFix", NavSatFix),
        args.imu_topic: ("sensor_msgs/msg/Imu", Imu),
    }
    for topic, (expected_type, _) in message_types.items():
        if available.get(topic) != expected_type:
            raise RuntimeError(
                "topic {} has type {}, expected {}".format(
                    topic, available.get(topic, "missing"), expected_type
                )
            )
    while reader.has_next():
        topic, serialized_message, bag_time_ns = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(
            serialized_message, message_types[topic][1]
        )
        stamp_ns = (
            int(message.header.stamp.sec) * 1_000_000_000
            + int(message.header.stamp.nanosec)
        )
        stamp = (stamp_ns if stamp_ns else bag_time_ns) * 1.0e-9
        if topic == args.gnss_topic:
            if not all(math.isfinite(float(v)) for v in
                       (message.latitude, message.longitude, message.altitude)):
                continue
            gnss.append((stamp, *lla_to_ecef(
                float(message.latitude), float(message.longitude),
                float(message.altitude))))
        else:
            q = message.orientation
            values = tuple(float(v) for v in (q.x, q.y, q.z, q.w))
            norm = math.sqrt(sum(v * v for v in values))
            if math.isfinite(norm) and norm > 1.0e-8:
                imu.append((stamp, tuple(v / norm for v in values)))

    gnss.sort(key=lambda row: row[0])
    imu.sort(key=lambda row: row[0])
    imu_times = [row[0] for row in imu]
    rows = []
    for stamp, x, y, z in gnss:
        insertion = bisect.bisect_left(imu_times, stamp)
        candidates = [i for i in (insertion - 1, insertion)
                      if 0 <= i < len(imu_times)]
        if not candidates:
            continue
        index = min(candidates, key=lambda i: abs(imu_times[i] - stamp))
        if abs(imu_times[index] - stamp) > args.max_imu_dt:
            continue
        qx, qy, qz, qw = imu[index][1]
        rows.append((stamp, x, y, z, qx, qy, qz, qw))

    if len(rows) < 2:
        raise RuntimeError("fewer than two valid GNSS/IMU pairs")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", encoding="utf-8") as stream:
        stream.write("# timestamp(s) ecef_x(m) ecef_y(m) ecef_z(m) qx qy qz qw\n")
        for row in rows:
            stream.write("{:.9f} {:.6f} {:.6f} {:.6f} {:.9f} {:.9f} {:.9f} {:.9f}\n".format(*row))
    print("wrote {} ECEF-TUM rows to {}".format(len(rows), args.output))


if __name__ == "__main__":
    main()
