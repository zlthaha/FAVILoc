#!/usr/bin/env python3
"""Bridge a typed ROS 2 GPGGA message to sensor_msgs/NavSatFix."""

import math
import time


def decode_gpgga(message, horizontal_uere_m=1.5):
    """Convert a generated GPGGA message into ROS-independent fix values."""
    header = message.header
    stamp = header.stamp
    quality = int(message.quality)
    hdop = float(message.hdop)

    sigma = (max(0.5, hdop * horizontal_uere_m)
             if math.isfinite(hdop) and hdop > 0.0 else 100.0)
    variance = sigma * sigma

    return {
        "stamp_sec": int(stamp.sec),
        "stamp_nanosec": int(stamp.nanosec),
        "frame_id": header.frame_id or "gnss",
        "has_fix": 1 <= quality <= 5,
        "latitude": float(message.latitude) * (1.0 if message.north_south == "N" else -1.0),
        "longitude": float(message.longitude) * (1.0 if message.east_west == "E" else -1.0),
        "altitude": float(message.altitude) + float(message.geoid_separation),
        "covariance": [variance, 0.0, 0.0,
                       0.0, variance, 0.0,
                       0.0, 0.0, 4.0 * variance],
    }


def create_node():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rosidl_runtime_py.utilities import get_message
    from sensor_msgs.msg import NavSatFix, NavSatStatus

    class GpggaToNavSatFixNode(Node):
        def __init__(self):
            super().__init__("gpgga_to_navsatfix")
            self.declare_parameter("source_topic", "/gnss/data")
            self.declare_parameter("output_topic", "/vins/gnss/navsatfix")
            self.declare_parameter("source_message_type", "")
            self.declare_parameter("horizontal_uere_m", 1.5)

            source_topic = self.get_parameter("source_topic").value
            output_topic = self.get_parameter("output_topic").value
            source_type = self.get_parameter("source_message_type").value
            self.uere_m = float(self.get_parameter("horizontal_uere_m").value)
            if not source_type:
                raise RuntimeError(
                    "source_message_type is required; set it to the installed "
                    "ROS 2 custom message type, for example pkg/msg/Gpgga")
            try:
                source_class = get_message(source_type)
            except (AttributeError, ImportError, ModuleNotFoundError, ValueError) as exc:
                raise RuntimeError(
                    "Cannot load source_message_type '{}'. Build and source the "
                    "ROS 2 package that defines the GPGGA interface.".format(source_type)
                ) from exc

            self.publisher = self.create_publisher(NavSatFix, output_topic, 100)
            self.last_error_log = 0.0
            source_qos = QoSProfile(
                depth=100,
                reliability=ReliabilityPolicy.BEST_EFFORT,
            )
            self.subscription = self.create_subscription(
                source_class, source_topic, self.callback, source_qos)
            self.get_logger().info(
                "GPGGA GNSS bridge: {} [{}] -> {}, horizontal UERE {:.2f} m".format(
                    source_topic, source_type, output_topic, self.uere_m))

        def callback(self, source):
            try:
                fix = decode_gpgga(source, self.uere_m)
            except (AttributeError, TypeError, ValueError, OverflowError) as exc:
                now = time.monotonic()
                if now - self.last_error_log >= 5.0:
                    self.get_logger().error("Cannot convert GPGGA message: {}".format(exc))
                    self.last_error_log = now
                return

            msg = NavSatFix()
            msg.header.stamp.sec = fix["stamp_sec"]
            msg.header.stamp.nanosec = fix["stamp_nanosec"]
            msg.header.frame_id = fix["frame_id"]
            msg.status.status = (NavSatStatus.STATUS_FIX if fix["has_fix"]
                                 else NavSatStatus.STATUS_NO_FIX)
            msg.status.service = NavSatStatus.SERVICE_GPS
            msg.latitude = fix["latitude"]
            msg.longitude = fix["longitude"]
            msg.altitude = fix["altitude"]
            msg.position_covariance = fix["covariance"]
            msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
            self.publisher.publish(msg)

    return GpggaToNavSatFixNode()


def main(args=None):
    import rclpy

    rclpy.init(args=args)
    node = None
    try:
        node = create_node()
        rclpy.spin(node)
    except RuntimeError as exc:
        print("gpgga_to_navsatfix: {}".format(exc))
        raise SystemExit(2)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
