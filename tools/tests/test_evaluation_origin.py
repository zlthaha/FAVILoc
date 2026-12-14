"""Regression tests for absolute Fusion ENU scoring, without ROS or a bag."""

from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import evaluate_loose_vpr as evaluate
import fusion_origin as runner


class EvaluationOriginTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.run = Path(temp.name)
        self.gt = self.run / "reference.txt"
        # At 0 deg latitude/longitude ECEF +Y is east, +Z is north.
        self.gt.write_text("1 6378137 1800 4\n2 6378137 1801 5\n")
        self.config = self.run / "runtime/fusion_config.yaml"
        self.config.parent.mkdir()
        self.config.write_text("gt_file_path: ''\nmap_origin_latitude_deg: 0\n"
                               "map_origin_longitude_deg: 0\nmap_origin_altitude_m: 20\n")

    def positions(self, **kwargs):
        return evaluate.load_ground_truth(self.gt, run_dir=self.run, **kwargs)[1]

    def test_map_origin_retains_absolute_displacement(self):
        np.testing.assert_allclose(self.positions(), [[1800, 4, -20], [1801, 5, -20]])
        np.testing.assert_allclose(self.positions(first_gt_origin=True)[0], 0)
        np.testing.assert_allclose(self.positions(enu_origin=(0, 0, 5))[0], [1800, 4, -5])

    def test_explicit_ecef_origin(self):
        _, xyz, _ = evaluate.load_ground_truth(self.gt, enu_origin_ecef=(6378137, 0, 0))
        np.testing.assert_allclose(xyz, [[1800, 4, 0], [1801, 5, 0]])

    def test_capture_and_reload_effective_origin(self):
        params = dict(effective_map_origin_latitude_deg=0,
                      effective_map_origin_longitude_deg=90,
                      effective_map_origin_altitude_m=10, enu_origin_source="ground_truth")
        read = Mock(return_value=[Mock(type=3, double_value=x) for x in (0.0, 90.0, 10.0)] +
                                 [Mock(type=4, string_value="ground_truth")])
        self.assertEqual(runner.capture_fusion_origin(read, self.run), params)
        read.assert_called_once_with(list(params))
        self.gt.write_text("1 -8 6378147 1\n2 -10 6378147 2\n")
        np.testing.assert_allclose(self.positions(), [[8, 1, 0], [10, 2, 0]], atol=1e-8)

    def test_legacy_snapshot_and_log(self):
        (self.run / "launch.log").write_text(
            "Loose VPR fusion ready: ENU_origin=(0, 0, 3.5) source=configuration\n")
        self.assertAlmostEqual(self.positions()[0, 2], -3.5)
        (self.run / "ros_parameters.yaml").write_text(
            "loose_vpr_fusion:\n  effective_map_origin_latitude_deg: 0\n"
            "  effective_map_origin_longitude_deg: 0\n  effective_map_origin_altitude_m: 6\n")
        self.assertAlmostEqual(self.positions()[0, 2], -6)

    def test_runtime_gt_is_not_necessarily_evaluation_gt(self):
        original = self.run / "original.txt"
        original.write_text("0 6378180 0 0 0 0 0 0\n1 6378137 0 0 0 0 0 1\n")
        self.config.write_text("gt_file_path: " + str(original) + "\n")
        np.testing.assert_allclose(self.positions()[0], [1800, 4, 0])

    def test_invalid_metadata_does_not_silently_change_frames(self):
        (self.run / "live_enu_origin.yaml").write_text("effective_map_origin_altitude_m: 0\n")
        with self.assertRaises(ValueError):
            self.positions()
        with self.assertRaises(ValueError):
            self.positions(enu_origin=(91, 0, 0))

    def test_local_enu_untouched(self):
        self.gt.write_text("1 1 2 3\n2 4 5 6\n")
        np.testing.assert_array_equal(self.positions(), [[1, 2, 3], [4, 5, 6]])


if __name__ == "__main__":
    unittest.main()
