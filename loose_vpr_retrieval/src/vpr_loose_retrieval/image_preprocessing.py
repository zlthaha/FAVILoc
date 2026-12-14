"""Image and validity-mask preprocessing for loose VPR retrieval."""

from __future__ import absolute_import

import math

import cv2
import numpy as np
from PIL import Image as PILImage


_IMAGENET_MEAN_RGB = (124, 116, 104)


def image_message_to_rgb(message):
    """Convert supported ROS uint8 encodings to contiguous RGB data."""
    encoding = str(message.encoding).lower()
    layouts = {
        "rgb8": (3, False, False),
        "bgr8": (3, True, False),
        "rgba8": (4, False, True),
        "bgra8": (4, True, True),
        "mono8": (1, False, False),
        "8uc1": (1, False, False),
        "8uc3": (3, True, False),
    }
    if encoding not in layouts:
        raise ValueError("unsupported query image encoding: {}".format(message.encoding))
    channels, bgr, drop_alpha = layouts[encoding]
    height, width, step = int(message.height), int(message.width), int(message.step)
    if height <= 0 or width <= 0 or step < width * channels:
        raise ValueError("query image has invalid dimensions or step")
    data = np.frombuffer(message.data, dtype=np.uint8)
    if data.size < height * step:
        raise ValueError("query image data is truncated")
    pixels = data[:height * step].reshape(height, step)[:, :width * channels]
    pixels = pixels.reshape(height, width, channels)
    if channels == 1:
        return np.repeat(pixels, 3, axis=2)
    if drop_alpha:
        pixels = pixels[:, :, :3]
    if bgr:
        pixels = pixels[:, :, ::-1]
    return np.ascontiguousarray(pixels)


def image_message_to_mask(message, expected_shape):
    """Decode a Contract-v8 mono8 validity mask with ROS row padding."""
    encoding = str(message.encoding).lower()
    if encoding not in ("mono8", "8uc1"):
        raise ValueError("unsupported query mask encoding: {}".format(message.encoding))
    height, width, step = int(message.height), int(message.width), int(message.step)
    if (height, width) != tuple(expected_shape) or step < width:
        raise ValueError("query validity mask geometry differs from the image")
    data = np.frombuffer(message.data, dtype=np.uint8)
    if data.size < height * step:
        raise ValueError("query validity mask data is truncated")
    pixels = data[:height * step].reshape(height, step)[:, :width]
    return np.ascontiguousarray(np.where(pixels > 0, 255, 0).astype(np.uint8))


def apply_query_clahe(rgb_image):
    """Enhance query luminance in LAB while preserving chroma channels."""
    image = np.ascontiguousarray(np.asarray(rgb_image, dtype=np.uint8))
    if image.ndim != 3 or image.shape[2] != 3:
        raise ValueError("CLAHE expects an RGB uint8 query image")
    lab = cv2.cvtColor(image, cv2.COLOR_RGB2LAB)
    luminance, channel_a, channel_b = cv2.split(lab)
    clahe = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8))
    enhanced = cv2.merge((clahe.apply(luminance), channel_a, channel_b))
    return np.ascontiguousarray(cv2.cvtColor(enhanced, cv2.COLOR_LAB2RGB))


def fill_invalid_rgb(rgb_image, valid_mask):
    """Replace geometry padding by the DINO normalization mean."""
    image = _rgb_array(rgb_image).copy()
    mask = _mask_array(valid_mask, image.shape[:2])
    image[mask == 0] = _IMAGENET_MEAN_RGB
    return np.ascontiguousarray(image)


def _rgb_array(image):
    array = np.asarray(image, dtype=np.uint8)
    if array.ndim != 3 or array.shape[2] != 3 or array.shape[0] < 1 or array.shape[1] < 1:
        raise ValueError("expected a non-empty RGB uint8 image")
    return np.ascontiguousarray(array)


def _mask_array(mask, shape):
    array = np.asarray(mask, dtype=np.uint8)
    if array.ndim == 3:
        array = array[:, :, 0]
    if array.shape != tuple(shape):
        raise ValueError("validity mask shape does not match the image")
    return np.ascontiguousarray(np.where(array > 0, 255, 0).astype(np.uint8))


def rotate_rgb_expanded(rgb_image, angle_deg, input_valid_mask=None):
    """Rotate an RGB image on an expanded canvas and return its valid mask."""
    image = _rgb_array(rgb_image)
    angle_deg = float(angle_deg)
    if not math.isfinite(angle_deg):
        raise ValueError("rotation angle must be finite")
    source_mask = (np.full(image.shape[:2], 255, dtype=np.uint8)
                   if input_valid_mask is None
                   else _mask_array(input_valid_mask, image.shape[:2]))
    if abs(angle_deg) <= 1.0e-9:
        return image.copy(), source_mask

    resampling = getattr(PILImage, "Resampling", PILImage)
    rotated = PILImage.fromarray(image).rotate(
        angle_deg,
        resample=resampling.BILINEAR,
        expand=True,
        fillcolor=_IMAGENET_MEAN_RGB,
    )
    valid_mask = PILImage.fromarray(source_mask).rotate(
        angle_deg,
        resample=resampling.NEAREST,
        expand=True,
        fillcolor=0,
    )
    return (np.ascontiguousarray(np.asarray(rotated, dtype=np.uint8)),
            np.ascontiguousarray(np.asarray(valid_mask, dtype=np.uint8)))


def letterbox_rgb_and_mask(rgb_image, valid_mask, output_size=224):
    """Aspect-preserving resize into a square canvas without cropping."""
    image = _rgb_array(rgb_image)
    mask = _mask_array(valid_mask, image.shape[:2])
    output_size = int(output_size)
    if output_size < 1:
        raise ValueError("output_size must be positive")

    height, width = image.shape[:2]
    scale = min(float(output_size) / width, float(output_size) / height)
    resized_width = max(1, min(output_size, int(round(width * scale))))
    resized_height = max(1, min(output_size, int(round(height * scale))))
    resampling = getattr(PILImage, "Resampling", PILImage)
    resized_image = PILImage.fromarray(image).resize(
        (resized_width, resized_height), resample=resampling.LANCZOS
    )
    resized_mask = PILImage.fromarray(mask).resize(
        (resized_width, resized_height), resample=resampling.NEAREST
    )

    canvas = np.empty((output_size, output_size, 3), dtype=np.uint8)
    canvas[:, :] = _IMAGENET_MEAN_RGB
    canvas_mask = np.zeros((output_size, output_size), dtype=np.uint8)
    x0 = (output_size - resized_width) // 2
    y0 = (output_size - resized_height) // 2
    canvas[y0:y0 + resized_height, x0:x0 + resized_width] = np.asarray(resized_image)
    canvas_mask[y0:y0 + resized_height, x0:x0 + resized_width] = np.asarray(resized_mask)
    return np.ascontiguousarray(canvas), np.ascontiguousarray(canvas_mask)


def descriptor_patch_validity(valid_mask, patch_size, stride):
    """Return a row-major mask for DINO patches fully inside valid pixels."""
    mask = np.asarray(valid_mask, dtype=np.uint8)
    if mask.ndim != 2:
        raise ValueError("descriptor validity mask must be two-dimensional")
    patch_size = int(patch_size)
    if isinstance(stride, (tuple, list)):
        stride_y, stride_x = int(stride[0]), int(stride[1])
    else:
        stride_y = stride_x = int(stride)
    if patch_size < 1 or stride_y < 1 or stride_x < 1:
        raise ValueError("patch size and stride must be positive")
    height, width = mask.shape
    if height < patch_size or width < patch_size:
        return np.zeros((0,), dtype=np.bool_)

    # Integral sums preserve the full-patch validity rule without thousands
    # of Python/Numpy calls for each image.
    integral = np.pad((mask > 0).astype(np.int64), ((1, 0), (1, 0)))
    integral = integral.cumsum(axis=0).cumsum(axis=1)
    sums = (integral[patch_size:, patch_size:] - integral[:-patch_size, patch_size:]
            - integral[patch_size:, :-patch_size] + integral[:-patch_size, :-patch_size])
    return (sums[::stride_y, ::stride_x] == patch_size ** 2).reshape(-1)


def downstream_north_rotation_deg(north_rotation_valid,
                                  north_rotation_applied,
                                  north_rotation_deg):
    """Return only the North-up rotation not already applied by Query."""
    if north_rotation_applied or not north_rotation_valid:
        return 0.0
    return float(north_rotation_deg)
