"""ROS-independent helpers for ground-truth-oracle tile selection.

The oracle uses ground truth only to choose satellite tile IDs.  It never
turns ground-truth coordinates into a localization measurement; the normal
SuperPoint/LightGlue matcher remains responsible for that measurement.
"""

from __future__ import absolute_import

import bisect
import math

import numpy as np


_WGS84_A_M = 6378137.0
_WGS84_F = 1.0 / 298.257223563
_WGS84_E2 = _WGS84_F * (2.0 - _WGS84_F)
_MEAN_EARTH_RADIUS_M = 6371008.8


def geodetic_to_ecef(longitude_deg, latitude_deg, altitude_m=0.0):
    longitude = math.radians(float(longitude_deg))
    latitude = math.radians(float(latitude_deg))
    altitude = float(altitude_m)
    if not all(math.isfinite(value) for value in (longitude, latitude, altitude)):
        raise ValueError("geodetic coordinate must be finite")
    sin_latitude = math.sin(latitude)
    radius = _WGS84_A_M / math.sqrt(1.0 - _WGS84_E2 * sin_latitude * sin_latitude)
    return np.asarray([
        (radius + altitude) * math.cos(latitude) * math.cos(longitude),
        (radius + altitude) * math.cos(latitude) * math.sin(longitude),
        (radius * (1.0 - _WGS84_E2) + altitude) * sin_latitude,
    ], dtype=np.float64)


def ecef_to_geodetic(x_m, y_m, z_m):
    """Convert a finite WGS84 ECEF point to longitude, latitude and height."""
    x_m, y_m, z_m = float(x_m), float(y_m), float(z_m)
    if not all(math.isfinite(value) for value in (x_m, y_m, z_m)):
        raise ValueError("ECEF coordinate must be finite")
    longitude = math.atan2(y_m, x_m)
    horizontal = math.hypot(x_m, y_m)
    if horizontal < 1.0e-9:
        semi_minor = _WGS84_A_M * (1.0 - _WGS84_F)
        return 0.0, math.copysign(90.0, z_m), abs(z_m) - semi_minor

    latitude = math.atan2(z_m, horizontal * (1.0 - _WGS84_E2))
    altitude = 0.0
    for _ in range(12):
        sin_latitude = math.sin(latitude)
        radius = _WGS84_A_M / math.sqrt(1.0 - _WGS84_E2 * sin_latitude * sin_latitude)
        cosine = math.cos(latitude)
        if abs(cosine) > 1.0e-12:
            altitude = horizontal / cosine - radius
        else:
            altitude = z_m / math.sin(latitude) - radius * (1.0 - _WGS84_E2)
        denominator = horizontal * (1.0 - _WGS84_E2 * radius / (radius + altitude))
        updated = math.atan2(z_m, denominator)
        if abs(updated - latitude) < 1.0e-13:
            latitude = updated
            break
        latitude = updated
    return math.degrees(longitude), math.degrees(latitude), altitude


def ecef_to_enu(ecef, origin_longitude_deg, origin_latitude_deg, origin_altitude_m):
    point = np.asarray(ecef, dtype=np.float64).reshape(3)
    if not np.all(np.isfinite(point)):
        raise ValueError("ECEF coordinate must be finite")
    origin = geodetic_to_ecef(
        origin_longitude_deg, origin_latitude_deg, origin_altitude_m
    )
    longitude = math.radians(float(origin_longitude_deg))
    latitude = math.radians(float(origin_latitude_deg))
    delta = point - origin
    east = np.asarray([-math.sin(longitude), math.cos(longitude), 0.0])
    north = np.asarray([
        -math.sin(latitude) * math.cos(longitude),
        -math.sin(latitude) * math.sin(longitude),
        math.cos(latitude),
    ])
    up = np.asarray([
        math.cos(latitude) * math.cos(longitude),
        math.cos(latitude) * math.sin(longitude),
        math.sin(latitude),
    ])
    return np.asarray([
        float(np.dot(east, delta)),
        float(np.dot(north, delta)),
        float(np.dot(up, delta)),
    ])


class GroundTruthTimeline(object):
    """Sorted ECEF ground truth with bounded timestamp interpolation."""

    def __init__(self, timestamps, positions_ecef):
        timestamps = np.asarray(timestamps, dtype=np.float64).reshape(-1)
        positions = np.asarray(positions_ecef, dtype=np.float64)
        if positions.shape != (timestamps.size, 3) or timestamps.size == 0:
            raise ValueError("ground truth must contain timestamped ECEF triples")
        if not np.all(np.isfinite(timestamps)) or not np.all(np.isfinite(positions)):
            raise ValueError("ground truth contains a non-finite value")
        if timestamps.size > 1 and np.any(np.diff(timestamps) <= 0.0):
            raise ValueError("ground-truth timestamps must be strictly increasing")
        self.timestamps = timestamps
        self.positions_ecef = positions

    @classmethod
    def from_file(cls, path):
        samples = {}
        with open(path, "r") as stream:
            for line_number, raw in enumerate(stream, 1):
                text = raw.strip()
                if not text or text.startswith("#"):
                    continue
                fields = text.replace(",", " ").split()
                if len(fields) < 4:
                    continue
                try:
                    values = tuple(float(value) for value in fields[:4])
                except ValueError:
                    continue
                if not all(math.isfinite(value) for value in values):
                    raise ValueError(
                        "ground truth contains a non-finite value at line {}".format(line_number)
                    )
                samples[values[0]] = values[1:4]
        if not samples:
            raise ValueError("ground-truth file contains no ECEF samples")
        ordered_times = sorted(samples)
        return cls(ordered_times, [samples[timestamp] for timestamp in ordered_times])

    def sample(self, timestamp, nearest_tolerance_sec, interpolation_max_gap_sec):
        timestamp = float(timestamp)
        nearest_tolerance_sec = float(nearest_tolerance_sec)
        interpolation_max_gap_sec = float(interpolation_max_gap_sec)
        if (not math.isfinite(timestamp) or nearest_tolerance_sec < 0.0 or
                interpolation_max_gap_sec <= 0.0):
            raise ValueError("invalid ground-truth synchronization limits")

        index = bisect.bisect_left(self.timestamps, timestamp)
        if index < self.timestamps.size and abs(self.timestamps[index] - timestamp) <= 1.0e-9:
            return {
                "timestamp": timestamp,
                "ecef": self.positions_ecef[index].copy(),
                "nearest_dt_sec": 0.0,
                "mode": "exact",
            }

        if 0 < index < self.timestamps.size:
            first_time = self.timestamps[index - 1]
            second_time = self.timestamps[index]
            gap = second_time - first_time
            if gap <= interpolation_max_gap_sec:
                alpha = (timestamp - first_time) / gap
                return {
                    "timestamp": timestamp,
                    "ecef": ((1.0 - alpha) * self.positions_ecef[index - 1] +
                             alpha * self.positions_ecef[index]),
                    "nearest_dt_sec": min(timestamp - first_time, second_time - timestamp),
                    "mode": "interpolated",
                }

        nearest_indices = []
        if index > 0:
            nearest_indices.append(index - 1)
        if index < self.timestamps.size:
            nearest_indices.append(index)
        if not nearest_indices:
            return None
        nearest_index = min(
            nearest_indices, key=lambda candidate: abs(self.timestamps[candidate] - timestamp)
        )
        nearest_dt = abs(self.timestamps[nearest_index] - timestamp)
        if nearest_dt > nearest_tolerance_sec:
            return None
        return {
            "timestamp": timestamp,
            "ecef": self.positions_ecef[nearest_index].copy(),
            "nearest_dt_sec": nearest_dt,
            "mode": "nearest",
        }


class OracleTileIndex(object):
    """Vectorized nearest-tile lookup in WGS84 longitude/latitude."""

    def __init__(self, tile_records):
        if not tile_records:
            raise ValueError("tile database is empty")
        self._records = list(tile_records)
        self._tile_ids = []
        longitudes = []
        latitudes = []
        seen = set()
        for record in self._records:
            tile_id = str(record.get("tile_id", "")).strip()
            longitude = float(record["lon"])
            latitude = float(record["lat"])
            if (not tile_id or tile_id in seen or not math.isfinite(longitude) or
                    not math.isfinite(latitude) or abs(latitude) >= 90.0 or
                    longitude < -180.0 or longitude > 180.0):
                raise ValueError("tile database contains an invalid or duplicate record")
            seen.add(tile_id)
            self._tile_ids.append(tile_id)
            longitudes.append(math.radians(longitude))
            latitudes.append(math.radians(latitude))
        self._longitudes = np.asarray(longitudes)
        self._latitudes = np.asarray(latitudes)

    def nearest(self, longitude_deg, latitude_deg, limit):
        longitude = math.radians(float(longitude_deg))
        latitude = math.radians(float(latitude_deg))
        limit = int(limit)
        if (not math.isfinite(longitude) or not math.isfinite(latitude) or
                abs(latitude) >= math.pi / 2.0 or limit <= 0):
            raise ValueError("invalid oracle tile query")
        delta_longitude = (self._longitudes - longitude + math.pi) % (2.0 * math.pi) - math.pi
        delta_latitude = self._latitudes - latitude
        haversine = (
            np.sin(0.5 * delta_latitude) ** 2 +
            math.cos(latitude) * np.cos(self._latitudes) *
            np.sin(0.5 * delta_longitude) ** 2
        )
        distances = 2.0 * _MEAN_EARTH_RADIUS_M * np.arcsin(
            np.sqrt(np.clip(haversine, 0.0, 1.0))
        )
        count = min(limit, distances.size)
        indices = np.argpartition(distances, count - 1)[:count]
        indices = indices[np.argsort(distances[indices], kind="stable")]
        return [
            (self._tile_ids[int(index)], float(distances[int(index)]))
            for index in indices
        ]
