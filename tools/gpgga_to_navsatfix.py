#!/usr/bin/env python3
"""Bridge recorded gnss_driver/gpgga_msg packets to sensor_msgs/NavSatFix."""

import math
import struct

import rospy
from sensor_msgs.msg import NavSatFix, NavSatStatus
from rospy.msg import AnyMsg


def decode_string(data, offset):
    size = struct.unpack_from("<I", data, offset)[0]
    offset += 4
    value = data[offset:offset + size].decode("utf-8", errors="replace")
    return value, offset + size


def decode_gpgga(data):
    offset = 0
    seq, secs, nsecs = struct.unpack_from("<III", data, offset)
    offset += 12
    frame_id, offset = decode_string(data, offset)
    sentence, offset = decode_string(data, offset)
    time_utc, latitude = struct.unpack_from("<dd", data, offset)
    offset += 16
    north_south, offset = decode_string(data, offset)
    longitude, = struct.unpack_from("<d", data, offset)
    offset += 8
    east_west, offset = decode_string(data, offset)
    quality, satellites = struct.unpack_from("<hh", data, offset)
    offset += 4
    hdop, altitude = struct.unpack_from("<dd", data, offset)
    offset += 16
    altitude_unit, offset = decode_string(data, offset)
    geoid_separation, = struct.unpack_from("<d", data, offset)
    offset += 8
    geoid_unit, offset = decode_string(data, offset)
    age, = struct.unpack_from("<h", data, offset)
    offset += 2
    rtk_id, offset = decode_string(data, offset)
    if offset != len(data):
        raise ValueError("unexpected trailing bytes in GPGGA message")
    return {
        "seq": seq, "secs": secs, "nsecs": nsecs, "frame_id": frame_id,
        "sentence": sentence, "time_utc": time_utc, "latitude": latitude,
        "north_south": north_south, "longitude": longitude,
        "east_west": east_west, "quality": quality, "satellites": satellites,
        "hdop": hdop, "altitude": altitude, "altitude_unit": altitude_unit,
        "geoid_separation": geoid_separation, "geoid_unit": geoid_unit,
        "age": age, "rtk_id": rtk_id,
    }


def main():
    rospy.init_node("gpgga_to_navsatfix")
    source_topic = rospy.get_param("~source_topic", "/gnss/data")
    output_topic = rospy.get_param("~output_topic", "/vins/gnss/navsatfix")
    uere_m = float(rospy.get_param("~horizontal_uere_m", 1.5))
    publisher = rospy.Publisher(output_topic, NavSatFix, queue_size=100)

    def callback(raw):
        try:
            fix = decode_gpgga(raw._buff)
        except (ValueError, UnicodeDecodeError, struct.error) as exc:
            rospy.logerr_throttle(5.0, "Cannot decode GPGGA message: %s", exc)
            return

        msg = NavSatFix()
        msg.header.seq = fix["seq"]
        msg.header.stamp = rospy.Time(fix["secs"], fix["nsecs"])
        msg.header.frame_id = fix["frame_id"] or "gnss"
        msg.status.status = (NavSatStatus.STATUS_FIX if 1 <= fix["quality"] <= 5
                             else NavSatStatus.STATUS_NO_FIX)
        msg.status.service = NavSatStatus.SERVICE_GPS
        msg.latitude = fix["latitude"] if fix["north_south"] == "N" else -fix["latitude"]
        msg.longitude = fix["longitude"] if fix["east_west"] == "E" else -fix["longitude"]
        msg.altitude = fix["altitude"] + fix["geoid_separation"]

        hdop = fix["hdop"]
        sigma = max(0.5, hdop * uere_m) if math.isfinite(hdop) and hdop > 0.0 else 100.0
        variance = sigma * sigma
        msg.position_covariance = [variance, 0.0, 0.0,
                                   0.0, variance, 0.0,
                                   0.0, 0.0, 4.0 * variance]
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        publisher.publish(msg)

    rospy.Subscriber(source_topic, AnyMsg, callback, queue_size=100)
    rospy.loginfo("GPGGA GNSS bridge: %s -> %s, horizontal UERE %.2f m",
                  source_topic, output_topic, uere_m)
    rospy.spin()


if __name__ == "__main__":
    main()
