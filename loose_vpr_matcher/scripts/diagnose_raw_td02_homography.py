#!/usr/bin/env python3
"""Publish rectified raw TD02 images for diagnostic-only VPR homography tests."""

import argparse
import threading
import time

import cv2
import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from cv_bridge import CvBridge
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from sensor_msgs.msg import CameraInfo, CompressedImage
from std_msgs.msg import Header
from vpr_loose_msgs.msg import LooseVprMeasurement, LooseVprQuery


FX, FY, CX, CY = 1195.0521207906766, 1182.9630662142304, 1002.6733832886946, 750.2384365311531
DISTORTION = np.array([-0.08683013432585018, 0.0701894251004425,
                       -0.0007017351213969548, -0.000460579496909797, 0.0])


def message_stamp_seconds(stamp):
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def open_bag(path, storage_id):
    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(path), storage_id=storage_id),
        ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"),
    )
    return reader


class RawQueryPublisher(Node):
    def __init__(self, args):
        super().__init__("td02_raw_homography_diagnostic")
        self.args = args
        self.bridge = CvBridge()
        self.query_pub = self.create_publisher(LooseVprQuery, args.query_topic, 2)
        self.extrinsic_pub = self.create_publisher(Odometry, args.extrinsic_topic, 2)
        self.condition = threading.Condition()
        self.results = {}
        self.subscriber = self.create_subscription(
            LooseVprMeasurement, args.measurement_topic, self._measurement, 20
        )
        self.K = np.array([[FX, 0.0, CX], [0.0, FY, CY], [0.0, 0.0, 1.0]])
        self.map_x, self.map_y = cv2.initUndistortRectifyMap(
            self.K, DISTORTION, None, self.K, (2048, 1536), cv2.CV_32FC1
        )
        source_mask = np.full((1536, 2048), 255, dtype=np.uint8)
        self.valid_mask = cv2.remap(
            source_mask, self.map_x, self.map_y, cv2.INTER_NEAREST,
            borderMode=cv2.BORDER_CONSTANT, borderValue=0,
        )
        self.camera_info = CameraInfo()
        self.camera_info.width, self.camera_info.height = 2048, 1536
        self.camera_info.distortion_model = "plumb_bob"
        self.camera_info.k = self.K.reshape(-1).tolist()
        self.camera_info.r = np.eye(3).reshape(-1).tolist()
        self.camera_info.p = [FX, 0.0, CX, 0.0,
                              0.0, FY, CY, 0.0,
                              0.0, 0.0, 1.0, 0.0]
        self.camera_info.d = [0.0] * 5

    def _measurement(self, message):
        key = (int(message.vio_epoch), int(message.query_id))
        with self.condition:
            self.results[key] = message
            self.condition.notify_all()

    def _publish(self, stamp, query_id, image):
        corrected = cv2.remap(
            image, self.map_x, self.map_y, cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT,
        )
        frame = "camera_optical"
        world = "td02_raw_diagnostic"
        query = LooseVprQuery()
        query.header = Header(stamp=stamp, frame_id=world)
        query.contract_version = LooseVprQuery.CONTRACT_VERSION
        query.vio_epoch = 1
        query.query_id = query_id
        query.image = self.bridge.cv2_to_imgmsg(corrected, encoding="bgr8")
        query.image.header = Header(stamp=stamp, frame_id=frame)
        query.valid_mask = self.bridge.cv2_to_imgmsg(self.valid_mask, encoding="mono8")
        query.valid_mask.header = Header(stamp=stamp, frame_id=frame)
        query.camera_info = self.camera_info
        query.camera_info.header = Header(stamp=stamp, frame_id=frame)
        query.image_is_rectified = True
        query.image_is_virtual_nadir = False
        query.body_attitude_valid = False
        query.body_attitude_time_error = Duration(sec=0, nanosec=0)
        query.q_vins_body = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        query.north_rotation_valid = False
        query.north_rotation_deg = 0.0
        query.north_rotation_source = LooseVprQuery.ROTATION_SOURCE_NONE
        query.north_rotation_applied = False

        extrinsic = Odometry()
        extrinsic.header = Header(stamp=stamp, frame_id="diagnostic_body")
        extrinsic.child_frame_id = frame
        extrinsic.pose.pose.orientation.w = 1.0
        self.extrinsic_pub.publish(extrinsic)
        self.query_pub.publish(query)

        key = (1, query_id)
        deadline = time.monotonic() + self.args.result_timeout
        with self.condition:
            while key not in self.results and rclpy.ok():
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return None
                self.condition.wait(min(remaining, 0.1))
            return self.results.pop(key, None)

    def run_bag(self):
        reader = open_bag(self.args.bag, self.args.storage_id)
        topic_types = {item.name: item.type for item in reader.get_all_topics_and_types()}
        if self.args.image_topic not in topic_types:
            raise RuntimeError("Image topic not found in bag: " + self.args.image_topic)
        type_name = topic_types[self.args.image_topic]
        if type_name != "sensor_msgs/msg/CompressedImage":
            raise RuntimeError("Expected sensor_msgs/msg/CompressedImage, found " + type_name)

        bag_start = None
        next_sample = None
        stop_at = None
        query_id = 0
        while reader.has_next():
            topic, serialized, record_time_ns = reader.read_next()
            record_time = record_time_ns * 1e-9
            if bag_start is None:
                bag_start = record_time
                next_sample = bag_start + self.args.start_sec
                stop_at = (bag_start + self.args.stop_sec
                           if self.args.stop_sec is not None else float("inf"))
            if topic != self.args.image_topic:
                continue

            message = deserialize_message(serialized, CompressedImage)
            stamp_sec = message_stamp_seconds(message.header.stamp)
            if stamp_sec < next_sample:
                continue
            if stamp_sec > stop_at:
                break
            encoded = np.frombuffer(message.data, dtype=np.uint8)
            image = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
            if image is None or image.shape[:2] != (1536, 2048):
                self.get_logger().warning(
                    "Skip undecodable or unexpected image at %.6f" % stamp_sec
                )
                next_sample += self.args.sample_interval
                continue
            query_id += 1
            result = self._publish(message.header.stamp, query_id, image)
            if result is None:
                print("query={} stamp={:.3f} result=TIMEOUT".format(query_id, stamp_sec), flush=True)
            else:
                print(
                    "query={} stamp={:.3f} status={} tile={} inliers={} rmse_px={:.3f}".format(
                        query_id, stamp_sec, result.status, result.tile_id,
                        result.inlier_count, result.reprojection_rmse_px,
                    ), flush=True,
                )
            next_sample += self.args.sample_interval
        print("published_queries={}".format(query_id), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", help="rosbag2 directory")
    parser.add_argument("--storage-id", default="sqlite3")
    parser.add_argument("--image-topic", default="/camera_array/cam0/image_raw/compressed")
    parser.add_argument("--query-topic", default="/loose_vpr/query")
    parser.add_argument("--extrinsic-topic", default="/vins_estimator/extrinsic")
    parser.add_argument("--measurement-topic", default="/loose_vpr/measurement")
    parser.add_argument("--sample-interval", type=float, default=5.0)
    parser.add_argument("--start-sec", type=float, default=0.0)
    parser.add_argument("--stop-sec", type=float)
    parser.add_argument("--result-timeout", type=float, default=30.0)
    args = parser.parse_args()
    if args.sample_interval <= 0.0 or args.result_timeout <= 0.0:
        parser.error("sample interval and result timeout must be positive")

    rclpy.init()
    node = RawQueryPublisher(args)
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    try:
        node.run_bag()
    finally:
        rclpy.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()


if __name__ == "__main__":
    main()
