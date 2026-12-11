#!/usr/bin/env python3
"""Publish rectified raw TD02 images for diagnostic-only VPR homography tests."""

import argparse
import threading
import time

import cv2
import numpy as np
import rosbag
import rospy
from cv_bridge import CvBridge
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, CompressedImage
from std_msgs.msg import Header
from vpr_loose_msgs.msg import LooseVprMeasurement, LooseVprQuery


FX, FY, CX, CY = 1195.0521207906766, 1182.9630662142304, 1002.6733832886946, 750.2384365311531
DISTORTION = np.array([-0.08683013432585018, 0.0701894251004425,
                       -0.0007017351213969548, -0.000460579496909797, 0.0])


class RawQueryPublisher:
    def __init__(self, args):
        rospy.init_node("td02_raw_homography_diagnostic", anonymous=False)
        self.args = args
        self.bridge = CvBridge()
        self.query_pub = rospy.Publisher(args.query_topic, LooseVprQuery, queue_size=2)
        self.extrinsic_pub = rospy.Publisher(args.extrinsic_topic, Odometry, queue_size=2)
        self.condition = threading.Condition()
        self.results = {}
        self.subscriber = rospy.Subscriber(
            args.measurement_topic, LooseVprMeasurement, self._measurement, queue_size=20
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
        self.camera_info.K = self.K.reshape(-1).tolist()
        self.camera_info.R = np.eye(3).reshape(-1).tolist()
        self.camera_info.P = [FX, 0.0, CX, 0.0,
                              0.0, FY, CY, 0.0,
                              0.0, 0.0, 1.0, 0.0]
        self.camera_info.D = [0.0] * 5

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
        query.body_attitude_time_error = rospy.Duration(0.0)
        query.q_vins_body = Quaternion(0.0, 0.0, 0.0, 1.0)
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
            while key not in self.results and not rospy.is_shutdown():
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return None
                self.condition.wait(remaining)
            return self.results.pop(key, None)

    def run(self):
        topic = self.args.image_topic
        interval = self.args.sample_interval
        with rosbag.Bag(self.args.bag, "r") as bag:
            bag_start = bag.get_start_time()
            next_sample = bag_start + self.args.start_sec
            stop_at = (bag_start + self.args.stop_sec
                       if self.args.stop_sec is not None else float("inf"))
            query_id = 0
            for _, message, _ in bag.read_messages(topics=[topic]):
                stamp_sec = message.header.stamp.to_sec()
                if stamp_sec < next_sample:
                    continue
                if stamp_sec > stop_at:
                    break
                encoded = np.frombuffer(message.data, dtype=np.uint8)
                image = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
                if image is None or image.shape[:2] != (1536, 2048):
                    rospy.logwarn("Skip undecodable or unexpected image at %.6f", stamp_sec)
                    next_sample += interval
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
                next_sample += interval
        print("published_queries={}".format(query_id), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag")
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
    RawQueryPublisher(args).run()


if __name__ == "__main__":
    main()
