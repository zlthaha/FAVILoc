"""Small ROS2 helpers shared by the retrieval nodes."""

from __future__ import annotations

import time

from builtin_interfaces.msg import Duration
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy


def parameter_getter(node):
    """Return a rospy.get_param-shaped getter backed by declared ROS2 params."""
    def get_param(name, default=None):
        parameter_name = name.lstrip("~")
        if default is None:
            default = ""
        if not node.has_parameter(parameter_name):
            node.declare_parameter(parameter_name, default)
        return node.get_parameter(parameter_name).value

    return get_param


def stamp_to_nanoseconds(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def stamp_to_seconds(stamp):
    return stamp_to_nanoseconds(stamp) * 1.0e-9


def stamp_is_zero(stamp):
    return int(stamp.sec) == 0 and int(stamp.nanosec) == 0


def duration_from_seconds(seconds):
    nanoseconds = max(0, int(round(float(seconds) * 1.0e9)))
    result = Duration()
    result.sec, result.nanosec = divmod(nanoseconds, 1_000_000_000)
    return result


def transient_local_qos(depth):
    return QoSProfile(
        depth=int(depth),
        durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        reliability=QoSReliabilityPolicy.RELIABLE,
    )


def log_throttled(logger, last_log_times, level, key, interval_sec, message):
    now = time.monotonic()
    previous = last_log_times.get(key, float("-inf"))
    if now - previous < interval_sec:
        return
    last_log_times[key] = now
    getattr(logger, level)(message)
