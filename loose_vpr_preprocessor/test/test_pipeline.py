"""Geometry and radiometry checks independent of CUDA / ROS."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np
import rasterio
from rasterio.transform import Affine, from_origin

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from loose_vpr_preprocessor.pipeline import _axis_starts, build_tiles


class TileGeometryTest(unittest.TestCase):
    def build(self, folder, transform, crs="EPSG:32650", size=64,
              dtype="uint8", nodata=None, pixels=None, **options):
        source = Path(folder) / "satellite.tif"
        if pixels is None:
            pixels = np.full((3, size, size), np.iinfo(dtype).max // 2, dtype=dtype)
        with rasterio.open(str(source), "w", driver="GTiff", width=size, height=size,
                           count=3, dtype=dtype, crs=crs, transform=transform,
                           nodata=nodata) as dataset:
            dataset.write(pixels)
        config = dict(satellite_image=str(source), database_id="test-map", map_name="test",
                      crop_size_m=32.0, step_divisor=2, gamma=1, output_tile_size_px=0)
        config.update(options)
        path, manifest = build_tiles(config, Path(folder) / "output")
        self.assertEqual(json.loads(path.read_text())["tile_count"], manifest["tile_count"])
        return manifest

    def test_edge_coverage_without_duplicates(self):
        self.assertEqual(_axis_starts(100, 40, 20), [0, 20, 40, 60])
        self.assertEqual(_axis_starts(101, 40, 20), [0, 20, 40, 60, 61])
        self.assertEqual(_axis_starts(40, 40, 20), [0])
        with self.assertRaises(ValueError):
            _axis_starts(39, 40, 20)

    def test_resize_preserves_rotated_affine_and_center(self):
        from pyproj import Transformer
        transform = Affine.translation(500000, 4000000) * Affine.rotation(15) * Affine.scale(1, -1)
        with tempfile.TemporaryDirectory() as folder:
            manifest = self.build(folder, transform, output_tile_size_px=16)
            self.assertEqual(manifest["tile_count"], 9)
            centers = []
            for tile in manifest["tiles"]:
                x, y, width, height = tile["source_window"]
                self.assertEqual((width, height), (32, 32))
                affine = tile["affine"]
                actual = Affine(affine["resolution_x"], affine["rotation_x"], affine["top_left_x"],
                                affine["rotation_y"], affine["resolution_y"], affine["top_left_y"])
                expected = transform * Affine.translation(x, y) * Affine.scale(2)
                self.assertTrue(actual.almost_equals(expected))
                center = transform * (x + 16, y + 16)
                lon, lat = Transformer.from_crs(manifest["crs"], "EPSG:4326", always_xy=True).transform(*center)
                self.assertAlmostEqual(tile["lon"], lon, places=10)
                self.assertAlmostEqual(tile["lat"], lat, places=10)
                self.assertEqual((tile["width"], tile["height"]), (16, 16))
                centers.append((tile["lon"], tile["lat"]))
            self.assertEqual(len(set(centers)), 9)

    def test_uint16_scaling_and_fractional_side(self):
        from PIL import Image
        with tempfile.TemporaryDirectory() as folder:
            manifest = self.build(folder, from_origin(500000, 4000000, 1, 1),
                                  dtype="uint16", crop_size_m=32.5)
            tile = manifest["tiles"][0]
            self.assertTrue(tile["tile_id"].endswith("@32.5"))
            image = np.asarray(Image.open(str(Path(folder) / "output" / tile["image_file"])))
            self.assertEqual(image.dtype, np.uint8)
            self.assertTrue(np.all(image == 127))

    def test_geographic_source_is_converted_to_meters(self):
        with tempfile.TemporaryDirectory() as folder:
            manifest = self.build(folder, from_origin(120, 36, 0.00001, 0.00001),
                                  crs="EPSG:4326", crop_size_m=20)
            self.assertEqual(manifest["crs"], "EPSG:32651")
            self.assertGreater(manifest["tile_count"], 1)
            for tile in manifest["tiles"]:
                affine = tile["affine"]
                self.assertGreater(affine["resolution_x"], 0.1)
                self.assertLess(abs(affine["resolution_x"] * tile["width"] - 20), 1.0)
                self.assertLess(abs(tile["lon"] - 120), 0.01)
                self.assertLess(abs(tile["lat"] - 36), 0.01)

    def test_nodata_windows_are_skipped(self):
        pixels = np.zeros((3, 64, 64), dtype=np.uint8)
        pixels[:, :32, :32] = 100
        with tempfile.TemporaryDirectory() as folder:
            manifest = self.build(folder, from_origin(500000, 4000000, 1, 1),
                                  pixels=pixels, nodata=0)
            self.assertEqual(manifest["tile_count"], 4)
            self.assertEqual(manifest["skipped_nodata_windows"], 5)

    def test_invalid_name_and_numeric_parameters(self):
        for options in ({"map_name": "../escape"}, {"gamma": float("nan")},
                        {"crop_size_m": float("inf")}, {"output_tile_size_px": -1}):
            with self.subTest(options=options), tempfile.TemporaryDirectory() as folder:
                with self.assertRaises(ValueError):
                    self.build(folder, from_origin(500000, 4000000, 1, 1), **options)


if __name__ == "__main__":
    unittest.main()
