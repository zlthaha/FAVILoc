#!/usr/bin/env python3
"""Replace selected ROS1 Image topics with PNG or JPEG CompressedImage topics.

Other messages are copied as serialized bytes. Before publishing the new bag,
read it back completely and compare all restored messages and record timestamps
against per-topic SHA256 digests. PNG pixels must match the source exactly;
JPEG pixels must match the encoder's decoded output, with source metadata
preserved and pixel PSNR reported separately.
"""

import argparse
from collections import Counter, defaultdict, deque
from concurrent.futures import ThreadPoolExecutor
import hashlib
import io
import json
import os
from pathlib import Path
import shutil
import struct
import time

import cv2
import numpy as np
import rosbag
from sensor_msgs.msg import CompressedImage, Image


def serialize(message):
    stream = io.BytesIO()
    message.serialize(stream)
    return stream.getvalue()


def fingerprint(digests, counts, topic, payload, stamp):
    digests[topic].update(struct.pack("<IIQ", stamp.secs, stamp.nsecs, len(payload)))
    digests[topic].update(payload)
    counts[topic] += 1


def encode_image(payload, codec, level, quality):
    message = Image().deserialize(payload)
    channels = {"rgb8": 3, "bgr8": 3, "mono8": 1}.get(message.encoding)
    if channels is None:
        raise ValueError("Supported image encodings: rgb8, bgr8, mono8; got " + message.encoding)
    if (message.is_bigendian or message.step != message.width * channels or
            len(message.data) != message.step * message.height):
        raise ValueError("Only tightly packed, little-endian 8-bit images are supported")
    shape = (message.height, message.width, channels) if channels == 3 else (message.height, message.width)
    pixels = np.frombuffer(message.data, dtype=np.uint8).reshape(shape)
    if message.encoding == "rgb8":
        pixels = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
    options = ([cv2.IMWRITE_PNG_COMPRESSION, level] if codec == "png" else
               [cv2.IMWRITE_JPEG_QUALITY, quality])
    ok, encoded = cv2.imencode("." + codec, pixels, options)
    if not ok:
        raise RuntimeError(codec.upper() + " encoding failed")
    pixel_format = " bgr8" if channels == 3 else ""
    compressed = CompressedImage(
        header=message.header,
        format=message.encoding + "; " + codec + " compressed" + pixel_format,
        data=encoded.tobytes(),
    )
    compressed_payload = serialize(compressed)
    reference = payload
    psnr = None
    if codec == "jpeg":
        reference = restore_image(compressed_payload)
        restored = Image().deserialize(reference)
        if (restored.header != message.header or restored.height != message.height or
                restored.width != message.width or restored.encoding != message.encoding or
                restored.is_bigendian != message.is_bigendian or restored.step != message.step):
            raise RuntimeError("JPEG conversion changed image metadata")
        decoded = np.frombuffer(restored.data, dtype=np.uint8).reshape(shape)
        original = np.frombuffer(message.data, dtype=np.uint8).reshape(shape)
        psnr = float(cv2.PSNR(original, decoded))
    raw = (CompressedImage._type, compressed_payload, CompressedImage._md5sum, CompressedImage)
    return raw, reference, psnr


def restore_image(payload):
    message = CompressedImage().deserialize(payload)
    encoding, suffix = message.format.split("; ", 1)
    codec = suffix.split(" ", 1)[0]
    expected_suffix = codec + " compressed" + (" bgr8" if encoding in {"rgb8", "bgr8"} else "")
    if (codec not in {"png", "jpeg"} or encoding not in {"rgb8", "bgr8", "mono8"} or
            suffix != expected_suffix):
        raise ValueError("Unexpected compressed image format: " + message.format)
    pixels = cv2.imdecode(np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
    if pixels is None:
        raise RuntimeError(codec.upper() + " decoding failed")
    if encoding == "rgb8":
        pixels = cv2.cvtColor(pixels, cv2.COLOR_BGR2RGB)
    channels = 1 if encoding == "mono8" else 3
    if pixels.dtype != np.uint8 or pixels.ndim != (2 if channels == 1 else 3):
        raise ValueError("Decoded image has the wrong pixel layout")
    original = Image(
        header=message.header, height=pixels.shape[0], width=pixels.shape[1],
        encoding=encoding, is_bigendian=0, step=pixels.shape[1] * channels,
        data=pixels.tobytes(),
    )
    return serialize(original)


def convert(source, target, image_topics, workers, level, codec="png", quality=95):
    source = source.resolve()
    target = target.resolve()
    partial = target.with_name(target.name + ".partial")
    report_path = target.with_name(target.name + ".validation.json")
    for path in (target, partial, report_path):
        if path.exists():
            raise FileExistsError("Refusing to overwrite " + str(path))
    if not source.is_file() or not target.parent.is_dir():
        raise ValueError("Input file and output parent directory must exist")
    source_stat = source.stat()
    converted = {topic: topic.rstrip("/") + "/compressed" for topic in image_topics}
    reverse = {destination: topic for topic, destination in converted.items()}
    expected = defaultdict(hashlib.sha256)
    expected_counts = Counter()
    actual = defaultdict(hashlib.sha256)
    actual_counts = Counter()
    source_types = {}
    image_count = 0
    psnr_sum = 0.0
    psnr_min = float("inf")
    psnr_max = float("-inf")
    started = time.monotonic()
    last_progress = started
    cv2.setNumThreads(1)

    def progress(stage, messages, images, total):
        nonlocal last_progress
        now = time.monotonic()
        if now - last_progress >= 20 or messages == total:
            size = (partial.stat().st_size if partial.exists() else 0) / 1024**3
            print("%s %s: %d/%d messages (%.1f%%), %d images, %.2f GiB, %.0f s" %
                  (source.name, stage, messages, total, 100 * messages / max(1, total),
                   images, size, now - started), flush=True)
            if shutil.disk_usage(target.parent).free < 2 * 1024**3:
                raise RuntimeError("Less than 2 GiB of free disk space remains")
            last_progress = now

    setting = "PNG level %d" % level if codec == "png" else "JPEG quality %d" % quality
    print("Converting %s -> %s, %s, %d workers" %
          (source, target, setting, workers), flush=True)
    with rosbag.Bag(str(source), "r") as reader:
        info = reader.get_type_and_topic_info().topics
        for topic in converted:
            if topic not in info or info[topic].msg_type != Image._type:
                raise ValueError("Missing sensor_msgs/Image input: " + topic)
            if converted[topic] in info:
                raise ValueError("Output topic already exists: " + converted[topic])
        source_types = {topic: entry.msg_type for topic, entry in info.items()}
        total = sum(entry.message_count for entry in info.values())
        expected_image_count = sum(info[topic].message_count for topic in converted)
        queue = deque()
        written = 0
        with ThreadPoolExecutor(max_workers=workers) as pool, rosbag.Bag(
                str(partial), "w", chunk_threshold=4 * 1024**2) as writer:

            def drain_one():
                nonlocal written, image_count, psnr_sum, psnr_min, psnr_max
                topic, raw_or_future, stamp, header, is_image = queue.popleft()
                if is_image:
                    raw_or_future, reference, psnr = raw_or_future.result()
                    if psnr is not None:
                        psnr_sum += psnr
                        psnr_min = min(psnr_min, psnr)
                        psnr_max = max(psnr_max, psnr)
                    image_count += 1
                else:
                    reference = raw_or_future[1]
                fingerprint(expected, expected_counts, reverse.get(topic, topic), reference, stamp)
                writer.write(topic, raw_or_future, stamp, raw=True, connection_header=header)
                written += 1
                progress("write", written, image_count, total)

            for topic, raw, stamp, header in reader.read_messages(raw=True, return_connection_header=True):
                is_image = topic in converted
                if is_image:
                    header = dict(header)
                    output_topic = converted[topic]
                    header.update({
                        "topic": output_topic.encode(), "type": CompressedImage._type.encode(),
                        "md5sum": CompressedImage._md5sum.encode(),
                        "message_definition": CompressedImage._full_text.encode(),
                    })
                    pending = pool.submit(encode_image, raw[1], codec, level, quality)
                else:
                    output_topic, pending = topic, raw
                queue.append((output_topic, pending, stamp, header, is_image))
                if len(queue) >= workers * 32:
                    drain_one()
            while queue:
                drain_one()
    if image_count != expected_image_count:
        raise RuntimeError("Converted image count differs from source")
    print("%s: conversion complete; reading back every message and image" % source.name, flush=True)
    conversion_seconds = time.monotonic() - started
    verified_images = 0
    verified_messages = 0
    queue = deque()
    with ThreadPoolExecutor(max_workers=workers) as pool, rosbag.Bag(str(partial), "r") as reader:
        output_info = reader.get_type_and_topic_info().topics
        expected_types = {converted.get(topic, topic):
                          (CompressedImage._type if topic in converted else kind)
                          for topic, kind in source_types.items()}
        if {topic: item.msg_type for topic, item in output_info.items()} != expected_types:
            raise RuntimeError("Output topics/types differ from the requested mapping")

        def verify_one():
            nonlocal verified_images, verified_messages
            topic, payload_or_future, stamp, is_image = queue.popleft()
            if is_image:
                payload_or_future = payload_or_future.result()
                verified_images += 1
            fingerprint(actual, actual_counts, topic, payload_or_future, stamp)
            verified_messages += 1
            progress("verify", verified_messages, verified_images, total)

        for topic, raw, stamp in reader.read_messages(raw=True):
            is_image = topic in reverse
            payload = pool.submit(restore_image, raw[1]) if is_image else raw[1]
            queue.append((reverse.get(topic, topic), payload, stamp, is_image))
            if len(queue) >= workers * 32:
                verify_one()
        while queue:
            verify_one()
    if expected_counts != actual_counts or verified_images != image_count:
        raise RuntimeError("Read-back message counts differ from source")
    for topic, digest in expected.items():
        if digest.digest() != actual[topic].digest():
            raise RuntimeError("Message or timestamp mismatch on " + topic)
    final_source_stat = source.stat()
    if (source_stat.st_size, source_stat.st_mtime_ns) != (final_source_stat.st_size, final_source_stat.st_mtime_ns):
        raise RuntimeError("Input file changed during conversion")
    output_bytes = partial.stat().st_size
    report = {
        "source": str(source), "output": str(target),
        "source_bytes": source_stat.st_size, "output_bytes": output_bytes,
        "source_mtime_ns": source_stat.st_mtime_ns,
        "reduction_percent": 100 * (1 - output_bytes / source_stat.st_size),
        "codec": codec, "workers": workers,
        "image_topics": converted, "image_count": image_count,
        "message_count": sum(expected_counts.values()),
        "conversion_seconds": conversion_seconds,
        "total_seconds": time.monotonic() - started,
        "validation": ("PASS: every restored image, unchanged message and record timestamp matches" if codec == "png" else
                       "PASS: every image decodes and matches encoder output; image metadata, other messages and record timestamps preserved"),
        "fingerprint_format": "per-topic SHA256 over repeated little-endian uint32 secs, uint32 nsecs, uint64 serialized_length, serialized_Image_or_unchanged_message; JPEG Image pixels are decoded encoder output",
        "topics": {topic: {"input_type": source_types[topic],
                           "output_topic": converted.get(topic, topic),
                           "count": count, "sha256_restored_messages": expected[topic].hexdigest()}
                   for topic, count in sorted(expected_counts.items())},
    }
    if codec == "png":
        report["png_level"] = level
    else:
        report["jpeg_quality"] = quality
        report["image_psnr_db"] = {"mean": psnr_sum / image_count,
                                   "min": psnr_min, "max": psnr_max}
    # Hard-link publication refuses an existing destination, including one
    # created after preflight. Keep the verified partial if publication fails.
    os.link(str(partial), str(target))
    partial.unlink()
    with report_path.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, indent=2)
        stream.write("\n")
    print("DONE %s: %.2f -> %.2f GiB (%.1f%% smaller), %d images, all messages verified" %
          (target, source_stat.st_size / 1024**3, output_bytes / 1024**3,
           report["reduction_percent"], image_count), flush=True)
    print("Validation report: " + str(report_path), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--image-topic", action="append", required=True,
                        help="Raw Image topic to replace; repeat for multiple cameras")
    parser.add_argument("--workers", type=int, default=6)
    parser.add_argument("--codec", choices=("png", "jpeg"), default="png")
    parser.add_argument("--png-level", type=int, choices=range(10), default=1)
    parser.add_argument("--jpeg-quality", type=int, choices=range(1, 101), default=95)
    args = parser.parse_args()
    if args.workers < 1 or len(set(args.image_topic)) != len(args.image_topic):
        parser.error("workers must be positive; image topics must be unique")
    convert(args.input, args.output, args.image_topic, args.workers, args.png_level,
            args.codec, args.jpeg_quality)


if __name__ == "__main__":
    main()
