#!/usr/bin/env python3

import array
import sys

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


class CompressedImageRepublisher(Node):
    def __init__(self):
        super().__init__("compressed_image_republisher")
        self.declare_parameter("input_topic", "/camera_array/cam0/image_raw/compressed")
        self.declare_parameter("output_topic", "/camera_array/cam0/image_raw")
        input_topic = self.get_parameter("input_topic").value
        output_topic = self.get_parameter("output_topic").value
        self.publisher = self.create_publisher(Image, output_topic, qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            CompressedImage,
            input_topic,
            self._republish,
            qos_profile_sensor_data,
        )
        self.get_logger().info(f"Republishing {input_topic} to {output_topic}")

    def _republish(self, message):
        encoded = np.frombuffer(message.data, dtype=np.uint8)
        image = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
        if image is None:
            self.get_logger().warning("Unable to decode compressed camera image")
            return
        output = Image()
        output.header = message.header
        output.height, output.width = image.shape[:2]
        output.encoding = "bgr8"
        output.is_bigendian = sys.byteorder == "big"
        output.step = output.width * 3
        # Humble checks every element of a bytes sequence in this setter.
        # An explicitly typed array uses the ROS uint8[] fast path instead.
        output.data = array.array("B", image.tobytes())
        self.publisher.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = CompressedImageRepublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Launch sends SIGINT to every child during shutdown.  A second signal
        # can arrive while rclpy is waiting for DDS entities to be released;
        # keep that expected shutdown from being reported as a crashed node.
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
