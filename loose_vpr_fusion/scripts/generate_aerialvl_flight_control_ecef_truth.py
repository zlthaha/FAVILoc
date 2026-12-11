#!/usr/bin/env python3
"""Create ECEF-TUM ground truth from AerialVL FlightControlData and IMU.

TD_10 does not contain the GPGGA topic used by generate_ecef_tum.py. Its
FlightControlData reports plane longitude/latitude in 1e-7 degrees, altitude
in centimetres, and its header timestamp. Position is paired with the nearest
IMU orientation, matching the TD_03 ECEF-TUM generation convention.
"""

import argparse
import bisect
import math
from pathlib import Path

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message


WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)


def lla_to_ecef(latitude_deg, longitude_deg, height_m):
    latitude = math.radians(latitude_deg)
    longitude = math.radians(longitude_deg)
    sin_latitude = math.sin(latitude)
    cos_latitude = math.cos(latitude)
    prime_vertical = WGS84_A / math.sqrt(
        1.0 - WGS84_E2 * sin_latitude * sin_latitude
    )
    return (
        (prime_vertical + height_m) * cos_latitude * math.cos(longitude),
        (prime_vertical + height_m) * cos_latitude * math.sin(longitude),
        (prime_vertical * (1.0 - WGS84_E2) + height_m) * sin_latitude,
    )


def normalized_quaternion(orientation):
    q = [float(orientation.x), float(orientation.y),
         float(orientation.z), float(orientation.w)]
    norm = math.sqrt(sum(value * value for value in q))
    if not math.isfinite(norm) or norm < 1.0e-8:
        return None
    return tuple(value / norm for value in q)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", required=True, type=Path)
    parser.add_argument("--storage-id", default="sqlite3")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--flight-control-topic", default="/flight_control_data")
    parser.add_argument("--imu-topic", default="/imu/data")
    parser.add_argument("--max-imu-dt", type=float, default=0.05)
    args = parser.parse_args()
    if not args.bag.is_dir():
        raise FileNotFoundError(args.bag)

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
    flight_type = available.get(args.flight_control_topic)
    imu_type = available.get(args.imu_topic)
    if flight_type is None:
        raise RuntimeError("topic is absent from bag: {}".format(
            args.flight_control_topic))
    if imu_type != "sensor_msgs/msg/Imu":
        raise RuntimeError("IMU topic has type {}, expected sensor_msgs/msg/Imu".format(
            imu_type or "missing"))
    message_types = {
        args.flight_control_topic: get_message(flight_type),
        args.imu_topic: get_message(imu_type),
    }

    flight_rows = []
    imu_rows = []
    while reader.has_next():
        topic, serialized_message, _ = reader.read_next()
        if topic not in message_types:
            continue
        message = deserialize_message(serialized_message, message_types[topic])
        stamp = (
            int(message.header.stamp.sec) * 1_000_000_000
            + int(message.header.stamp.nanosec)
        ) * 1.0e-9
        if topic == args.flight_control_topic:
            if not hasattr(message, "plane_longitude"):
                raise RuntimeError("message lacks FlightControlData position fields")
            # These fields are historically named in reverse for degree coordinates.
            latitude = float(message.plane_longitude) * 1.0e-7
            longitude = float(message.plane_latitude) * 1.0e-7
            height = float(message.plane_altitude) * 0.01
            if not (-90.0 <= latitude <= 90.0 and
                    -180.0 <= longitude <= 180.0 and
                    all(math.isfinite(v) for v in (stamp, height))):
                continue
            flight_rows.append((stamp, *lla_to_ecef(latitude,
                                                    longitude, height)))
        else:
            quaternion = normalized_quaternion(message.orientation)
            if quaternion is not None:
                imu_rows.append((stamp, quaternion))

    if not flight_rows or not imu_rows:
        raise RuntimeError("no valid flight-control positions or IMU orientations")
    flight_rows.sort(key=lambda row: row[0])
    imu_rows.sort(key=lambda row: row[0])
    imu_times = [row[0] for row in imu_rows]
    result = []
    skipped = 0
    for stamp, x, y, z in flight_rows:
        index = bisect.bisect_left(imu_times, stamp)
        candidates = [candidate for candidate in (index - 1, index)
                      if 0 <= candidate < len(imu_rows)]
        if not candidates:
            skipped += 1
            continue
        nearest = min(candidates, key=lambda candidate:
                      abs(imu_times[candidate] - stamp))
        if abs(imu_times[nearest] - stamp) > args.max_imu_dt:
            skipped += 1
            continue
        qx, qy, qz, qw = imu_rows[nearest][1]
        result.append((stamp, x, y, z, qx, qy, qz, qw))
    if not result:
        raise RuntimeError("no position had an IMU orientation within tolerance")

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", encoding="utf-8") as stream:
        stream.write("# timestamp(s) ecef_x(m) ecef_y(m) ecef_z(m) qx qy qz qw\n")
        for row in result:
            stream.write("{:.9f} {:.6f} {:.6f} {:.6f} {:.9f} {:.9f} {:.9f} {:.9f}\n".format(*row))
    print("Wrote {} ECEF-TUM poses to {} (skipped {})".format(
        len(result), args.output, skipped))
    print("first pose:", " ".join("{:.9f}".format(value)
                                  for value in result[0]))
    print("timestamp span: {:.9f} .. {:.9f}".format(result[0][0],
                                                    result[-1][0]))


if __name__ == "__main__":
    main()
