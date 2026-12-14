# Project tools

These tools support the whole repository. Module-specific engine/database
commands remain in [retrieval/scripts/](../loose_vpr_retrieval/scripts/README.md),
and Matcher/Fusion analysis tools remain with those modules.

| Tool | Purpose |
|---|---|
| `check_repository.py` | Validate repository links, metadata, launch XML, configuration layout and versioned artifact policy without ROS/GPU dependencies. |
| `render_results.py` | Generate the RMSE chart from Table 1 in `README.md`; `--check` detects a stale chart. |
| `evaluate_loose_vpr.py` | Score against interpolated GT in the [Fusion run frame](../eval/README.md#enu-origin); requires `--gt`, NumPy and PyYAML. |
| `gpgga_to_navsatfix.py` | ROS adapter for the recorded AerialVL `gnss_driver/gpgga_msg` wire layout; used by GNSS-assisted initialization. |
| `compress_image_bag.py` | Replace raw 8-bit Image topics with PNG or JPEG CompressedImage, preserve other messages, and verify a complete read-back. |
| `run_remaining_live1x.py` | Full online 1× validation; supports all configured AerialVL and Zhouzhi sequences. |

## Compressed image bags

Source ROS Noetic and use its system Python with OpenCV and NumPy. This tool
works offline without a ROS master and never overwrites the input or an
existing output. It supports tightly packed `rgb8`, `bgr8` and `mono8` images;
PNG preserves pixels, resolution, frame count and headers. Other topics are
copied as serialized bytes, including custom messages. All record timestamps
are preserved. The output remains `.partial` until a complete read-back has
verified per-topic SHA256 digests of every restored original message and
timestamp; a `.validation.json` report accompanies the final bag.

```bash
source /opt/ros/noetic/setup.bash
/usr/bin/python3 tools/compress_image_bag.py /data/4.bag /data/4_compressed.bag --image-topic /left_camera/image --workers 8
```

The raw camera topic becomes `/left_camera/image/compressed`. Keep the VINS
camera calibration and raw input topic unchanged, and run this bridge alongside
normal bag playback and the Zhouzhi pipeline:

```bash
rosrun image_transport republish compressed in:=/left_camera/image raw out:=/left_camera/image
```

For smaller bags using lossy JPEG at quality 95:

```bash
/usr/bin/python3 tools/compress_image_bag.py /data/4.bag /data/4_jpeg95.bag --image-topic /left_camera/image --codec jpeg --jpeg-quality 95 --workers 8
```

JPEG retains resolution, frame count and headers, but changes pixel values.
Its read-back checks every decoded image against the encoder's decoded output,
and verifies unchanged messages and timestamps. The report includes image PSNR
against the source; it does not claim pixel equality or unchanged localization
accuracy. Neither codec resamples or resizes images. Keep the original bags
until the converted data have been checked in the intended playback workflow.

## Complete-run batch runner

The runner records Fusion's effective origin in `live_enu_origin.yaml` and
the run manifest before playback. Both online scores use that snapshot.
The runner starts an isolated ROS master, snapshots five configs, rewrites
output paths into fresh case directories, runs the original sensor bag at 1×,
records telemetry and scores both online outputs. It rejects existing case
directories and defaults to preflight only. This is a supported dataset subset,
not a generic bag autodiscovery tool; other sequences use the central launch.

Source ROS and the built workspace, configure the sequence YAML resource paths,
and set `VPR_PYTHON`/`TENSORRT_LIBRARY_DIR` as in [installation](../docs/INSTALL.md).
Dataset-root defaults are under `~/Dataset/`. Override them explicitly elsewhere:

```bash
python3 tools/run_remaining_live1x.py --sequence TD03 --aerialvl-root /data/AerialVL/rosbag --archive-root /data/experiments/new_validation
```

For Zhouzhi, use `--zhouzhi-root /data/Zhouzhi` to override the default
`~/Dataset/Zhouzhi` directory for this ROS 1 runner.

The archive's parent directory must already exist. Add `--run` only when ready
to execute. Multiple `--sequence` arguments select a batch; omit them to run
the historical default set TD03/07/08/10 and Zhouzhi01/02. `--python-executable` and `--tensorrt-library-dir`
override the environment. See `--help` for the private master port and disk
space requirement. The scorer and GNSS adapter are now bundled here; the
runner no longer depends on a previous experiment archive or paper folder.

For Zhouzhi the runner prefers `Zhouzhi01.bag` and `Zhouzhi02.bag`,
falling back to `4.bag` and `9.bag`. It selects the image decoder from
the recorded topic types, not the filename. Each sequence uses
`groundtruth/{4,9}/groundtruth_ecef.txt` or the legacy
`groundtruth/{4,9}/groundtruth/gt.txt`. Pass `--zhouzhi-bag` only for
one selected Zhouzhi sequence. Incomplete cases fail the batch after
all scheduled sequences have been attempted.
