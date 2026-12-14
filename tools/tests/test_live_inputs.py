"""The player and recorder must agree even for renamed bags."""

from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import run_remaining_live1x as live


class LiveInputs(unittest.TestCase):
    def test_zhouzhi_published_names_and_truth(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            with patch.object(live, "ZHOUZHI_ROOT", root):
                for seq, number in (("Zhouzhi01", "4"), ("Zhouzhi02", "9")):
                    self.assertEqual(live.sequence_info(seq)["bag"], root / (number + ".bag"))
                    named = root / (seq + ".bag")
                    named.touch()
                    truth = root / "groundtruth" / number / "groundtruth_ecef.txt"
                    truth.parent.mkdir(parents=True)
                    truth.touch()
                    info = live.sequence_info(seq)
                    self.assertEqual(info["bag"], named)
                    self.assertEqual(info["gt"], truth)

    def test_camera_transport_uses_metadata(self):
        info = live.sequence_info("Zhouzhi02")
        raw = info["image_topic"]
        compressed = raw + "/compressed"
        topics = {compressed: {"type": "sensor_msgs/CompressedImage"}}
        live.select_camera_input(info, {"topics": topics})
        self.assertTrue(info["external_republish"])
        self.assertEqual(info["bag_image_topic"], compressed)
        self.assertEqual(info["image_topic"], raw)
        topics[raw] = {"type": "sensor_msgs/Image"}
        live.select_camera_input(info, {"topics": topics})
        self.assertFalse(info["external_republish"])
        self.assertEqual(info["bag_image_topic"], raw)
        with self.assertRaises(RuntimeError):
            live.select_camera_input(info, {"topics": {raw: {"type": "sensor_msgs/Imu"}}})

    def test_aerialvl_uses_existing_launch_decoder(self):
        info = live.sequence_info("TD03")
        live.select_camera_input(info, {"topics": {}})
        self.assertTrue(info["republish_compressed"])
        self.assertFalse(info["external_republish"])
