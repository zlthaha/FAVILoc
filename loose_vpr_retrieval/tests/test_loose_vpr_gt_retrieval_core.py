from __future__ import absolute_import

import math
import os
import tempfile
import unittest

import numpy as np

from vpr_loose_retrieval.experiments.gt_core import (
    GroundTruthTimeline,
    OracleTileIndex,
    ecef_to_enu,
    ecef_to_geodetic,
    geodetic_to_ecef,
)


class GroundTruthTimelineTest(unittest.TestCase):

    def test_exact_and_interpolated_ecef_samples(self):
        timeline = GroundTruthTimeline(
            [10.0, 11.0, 12.0],
            [[0.0, 0.0, 0.0], [2.0, 4.0, 6.0], [4.0, 8.0, 12.0]],
        )
        exact = timeline.sample(11.0, 0.6, 2.0)
        self.assertEqual(exact["mode"], "exact")
        np.testing.assert_allclose(exact["ecef"], [2.0, 4.0, 6.0])
        interpolated = timeline.sample(11.5, 0.6, 2.0)
        self.assertEqual(interpolated["mode"], "interpolated")
        np.testing.assert_allclose(interpolated["ecef"], [3.0, 6.0, 9.0])

    def test_rejects_timestamp_outside_tolerance(self):
        timeline = GroundTruthTimeline([10.0], [[1.0, 2.0, 3.0]])
        self.assertIsNone(timeline.sample(11.0, 0.6, 2.0))

    def test_loads_ecef_tum_prefix_and_ignores_pose_suffix(self):
        handle = tempfile.NamedTemporaryFile(mode="w", delete=False)
        try:
            handle.write("# t x y z qx qy qz qw\n")
            handle.write("1.0 2.0 3.0 4.0 0 0 0 1\n")
            handle.write("2.0 5.0 6.0 7.0 0 0 0 1\n")
            handle.close()
            timeline = GroundTruthTimeline.from_file(handle.name)
            self.assertEqual(timeline.timestamps.tolist(), [1.0, 2.0])
            np.testing.assert_allclose(timeline.positions_ecef[1], [5.0, 6.0, 7.0])
        finally:
            if not handle.closed:
                handle.close()
            os.unlink(handle.name)


class CoordinateConversionTest(unittest.TestCase):

    def test_wgs84_round_trip_and_enu_origin(self):
        longitude, latitude, altitude = 108.203125, 34.0703125, 438.2
        ecef = geodetic_to_ecef(longitude, latitude, altitude)
        recovered = ecef_to_geodetic(*ecef)
        self.assertAlmostEqual(recovered[0], longitude, places=9)
        self.assertAlmostEqual(recovered[1], latitude, places=9)
        self.assertAlmostEqual(recovered[2], altitude, places=4)
        np.testing.assert_allclose(
            ecef_to_enu(ecef, longitude, latitude, altitude),
            [0.0, 0.0, 0.0], atol=1.0e-8,
        )


class OracleTileIndexTest(unittest.TestCase):

    def test_returns_nearest_tiles_in_distance_order(self):
        records = [
            {"tile_id": "north", "lon": 108.0, "lat": 34.0010},
            {"tile_id": "centre", "lon": 108.0, "lat": 34.0000},
            {"tile_id": "far", "lon": 108.1, "lat": 34.1000},
            {"tile_id": "near", "lon": 108.0002, "lat": 34.0000},
        ]
        selected = OracleTileIndex(records).nearest(108.0, 34.0, 3)
        self.assertEqual([tile_id for tile_id, _ in selected], ["centre", "near", "north"])
        self.assertAlmostEqual(selected[0][1], 0.0, places=6)
        self.assertGreater(selected[2][1], selected[1][1])

    def test_rejects_duplicate_tile_id(self):
        with self.assertRaises(ValueError):
            OracleTileIndex([
                {"tile_id": "same", "lon": 108.0, "lat": 34.0},
                {"tile_id": "same", "lon": 108.1, "lat": 34.1},
            ])


if __name__ == "__main__":
    unittest.main()
