import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest


SCRIPT = Path(__file__).resolve().parents[1] / "gpgga_to_navsatfix.py"
SPEC = importlib.util.spec_from_file_location("gpgga_to_navsatfix", SCRIPT)
BRIDGE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(BRIDGE)


def sample_message(**overrides):
    values = {
        "header": SimpleNamespace(
            stamp=SimpleNamespace(sec=123, nanosec=456),
            frame_id="gps_ant",
        ),
        "quality": 4,
        "hdop": 0.8,
        "latitude": 37.5,
        "north_south": "S",
        "longitude": 122.25,
        "east_west": "W",
        "altitude": 12.0,
        "geoid_separation": 30.0,
    }
    values.update(overrides)
    return SimpleNamespace(**values)


class GpggaConversionTest(unittest.TestCase):
    def test_position_stamp_frame_and_covariance(self):
        fix = BRIDGE.decode_gpgga(sample_message())

        self.assertEqual((fix["stamp_sec"], fix["stamp_nanosec"]), (123, 456))
        self.assertEqual(fix["frame_id"], "gps_ant")
        self.assertTrue(fix["has_fix"])
        self.assertEqual(fix["latitude"], -37.5)
        self.assertEqual(fix["longitude"], -122.25)
        self.assertEqual(fix["altitude"], 42.0)
        self.assertAlmostEqual(fix["covariance"][0], 1.44)
        self.assertAlmostEqual(fix["covariance"][4], 1.44)
        self.assertAlmostEqual(fix["covariance"][8], 5.76)

    def test_missing_fix_and_invalid_hdop_use_conservative_variance(self):
        message = sample_message(
            header=SimpleNamespace(
                stamp=SimpleNamespace(sec=0, nanosec=0), frame_id=""),
            quality=0,
            hdop=float("nan"),
            north_south="N",
            east_west="E",
        )
        fix = BRIDGE.decode_gpgga(message)

        self.assertFalse(fix["has_fix"])
        self.assertEqual(fix["frame_id"], "gnss")
        self.assertEqual(fix["covariance"][0], 10000.0)
        self.assertEqual(fix["covariance"][8], 40000.0)

    def test_quality_range(self):
        self.assertFalse(BRIDGE.decode_gpgga(sample_message(quality=6))["has_fix"])


if __name__ == "__main__":
    unittest.main()
