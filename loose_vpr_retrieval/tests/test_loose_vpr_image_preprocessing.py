from __future__ import absolute_import

import unittest

import numpy as np

from vpr_loose_retrieval.image_preprocessing import (
    apply_query_clahe,
    descriptor_patch_validity,
    downstream_north_rotation_deg,
    fill_invalid_rgb,
    image_message_to_rgb,
    image_message_to_mask,
    letterbox_rgb_and_mask,
    rotate_rgb_expanded,
)


class LooseVprImagePreprocessingTest(unittest.TestCase):

    class ImageMessage(object):
        pass

    def test_downstream_rotation_skips_query_applied_north_up(self):
        self.assertEqual(downstream_north_rotation_deg(True, True, 42.0), 0.0)
        self.assertEqual(downstream_north_rotation_deg(True, False, 42.0), 42.0)
        self.assertEqual(downstream_north_rotation_deg(False, False, 0.0), 0.0)

    def test_ros_bgr_image_conversion_respects_step_padding(self):
        message = self.ImageMessage()
        message.encoding = "bgr8"
        message.height = 1
        message.width = 2
        message.step = 8
        message.data = bytes([1, 2, 3, 4, 5, 6, 99, 99])
        rgb = image_message_to_rgb(message)
        self.assertEqual(rgb.tolist(), [[[3, 2, 1], [6, 5, 4]]])

    def test_query_clahe_preserves_shape_and_uint8_type(self):
        image = np.full((32, 48, 3), 100, dtype=np.uint8)
        enhanced = apply_query_clahe(image)
        self.assertEqual(enhanced.shape, image.shape)
        self.assertEqual(enhanced.dtype, np.uint8)

    def test_ros_mask_conversion_respects_step_padding(self):
        message = self.ImageMessage()
        message.encoding = "mono8"
        message.height = 1
        message.width = 3
        message.step = 4
        message.data = bytes([0, 7, 255, 99])
        mask = image_message_to_mask(message, (1, 3))
        self.assertEqual(mask.tolist(), [[0, 255, 255]])

    def test_invalid_rgb_pixels_are_replaced_by_dino_mean(self):
        image = np.zeros((2, 3, 3), dtype=np.uint8)
        mask = np.full((2, 3), 255, dtype=np.uint8)
        mask[0, 0] = 0
        filled = fill_invalid_rgb(image, mask)
        self.assertEqual(filled[0, 0].tolist(), [124, 116, 104])
        self.assertEqual(filled[1, 1].tolist(), [0, 0, 0])

    def test_expanded_rotation_preserves_landscape_image_support(self):
        image = np.full((100, 140, 3), 200, dtype=np.uint8)
        rotated, mask = rotate_rgb_expanded(image, 90.0)
        self.assertEqual(rotated.shape[:2], (140, 100))
        self.assertEqual(mask.shape, rotated.shape[:2])
        self.assertGreaterEqual(np.count_nonzero(mask), 13900)

    def test_expanded_rotation_preserves_input_invalid_region(self):
        image = np.full((40, 60, 3), 200, dtype=np.uint8)
        source_mask = np.full((40, 60), 255, dtype=np.uint8)
        source_mask[:, :15] = 0
        _, mask = rotate_rgb_expanded(image, 0.0, source_mask)
        self.assertEqual(np.count_nonzero(mask), np.count_nonzero(source_mask))
        self.assertEqual(np.count_nonzero(mask[:, :15]), 0)

    def test_letterbox_keeps_full_landscape_width(self):
        image = np.full((100, 140, 3), 200, dtype=np.uint8)
        mask = np.full((100, 140), 255, dtype=np.uint8)
        boxed, boxed_mask = letterbox_rgb_and_mask(image, mask, 224)
        self.assertEqual(boxed.shape, (224, 224, 3))
        self.assertEqual(boxed_mask.shape, (224, 224))
        self.assertTrue(np.all(boxed_mask[:, 0] == 0) or np.all(boxed_mask[0] == 0))
        self.assertEqual(np.count_nonzero(boxed_mask[:, 0]), 160)

    def test_patch_validity_rejects_padding_and_partial_patches(self):
        mask = np.zeros((16, 16), dtype=np.uint8)
        mask[4:12, 4:12] = 255
        valid = descriptor_patch_validity(mask, patch_size=4, stride=(4, 4))
        self.assertEqual(valid.shape, (16,))
        self.assertEqual(int(np.count_nonzero(valid)), 4)


if __name__ == "__main__":
    unittest.main()
