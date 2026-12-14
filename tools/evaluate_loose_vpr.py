#!/usr/bin/env python3
"""Evaluate loose-VPR and companion VIO positions against interpolated ground truth.

The estimate timestamp offset follows evo's convention: the supplied offset is
added to estimate timestamps before ground-truth interpolation. Fusion/VPR use
absolute ENU metrics; an optional VIO baseline reports both metric SE(2) and
diagnostic Sim(2), plus fixed-distance local scale windows.
"""

import argparse
import csv
import math
import re
import sys
from pathlib import Path

import numpy as np
import yaml


def load_numeric_rows(path):
    rows = []
    with path.open("r", encoding="utf-8") as stream:
        for line_number, line in enumerate(stream, 1):
            stripped = line.strip()
            if not stripped or stripped.startswith("#"):
                continue
            try:
                rows.append([float(value) for value in stripped.split()])
            except ValueError as exception:
                raise ValueError(
                    "{}:{} is not a numeric trajectory row".format(path, line_number)
                ) from exception
    if not rows:
        raise ValueError("trajectory contains no numeric rows: {}".format(path))
    width = len(rows[0])
    if width < 4 or any(len(row) != width for row in rows):
        raise ValueError("trajectory rows have inconsistent or insufficient columns")
    return np.asarray(rows, dtype=np.float64)


def sort_and_deduplicate(timestamps, positions):
    order = np.argsort(timestamps, kind="stable")
    timestamps = timestamps[order]
    positions = positions[order]
    keep = np.ones(timestamps.size, dtype=bool)
    keep[:-1] = timestamps[:-1] != timestamps[1:]
    timestamps = timestamps[keep]
    positions = positions[keep]
    if timestamps.size < 2 or np.any(np.diff(timestamps) <= 0.0):
        raise ValueError("trajectory needs at least two strictly increasing timestamps")
    return timestamps, positions


def ecef_origin_rotation(origin_ecef):
    x, y, z = origin_ecef
    longitude = math.atan2(y, x)
    horizontal = math.hypot(x, y)
    semi_major = 6378137.0
    eccentricity_squared = 6.69437999014e-3
    latitude = math.atan2(z, horizontal * (1.0 - eccentricity_squared))
    for _ in range(12):
        sin_latitude = math.sin(latitude)
        prime_vertical = semi_major / math.sqrt(
            1.0 - eccentricity_squared * sin_latitude * sin_latitude
        )
        altitude = horizontal / math.cos(latitude) - prime_vertical
        latitude = math.atan2(
            z,
            horizontal
            * (1.0 - eccentricity_squared * prime_vertical / (prime_vertical + altitude)),
        )
    sin_latitude = math.sin(latitude)
    cos_latitude = math.cos(latitude)
    sin_longitude = math.sin(longitude)
    cos_longitude = math.cos(longitude)
    return np.asarray(
        [
            [-sin_longitude, cos_longitude, 0.0],
            [
                -sin_latitude * cos_longitude,
                -sin_latitude * sin_longitude,
                cos_latitude,
            ],
            [
                cos_latitude * cos_longitude,
                cos_latitude * sin_longitude,
                sin_latitude,
            ],
        ],
        dtype=np.float64,
    )


def wgs84_origin_ecef(latitude, longitude, altitude):
    if not (all(math.isfinite(v) for v in (latitude, longitude, altitude))
            and -90 < latitude < 90 and -180 <= longitude <= 180):
        raise ValueError("invalid ENU origin: expected latitude, longitude (degrees), height (m)")
    lat, lon = math.radians(latitude), math.radians(longitude)
    e2 = 6.6943799901413165e-3
    n = 6378137.0 / math.sqrt(1.0 - e2 * math.sin(lat)**2)
    return np.array([(n + altitude) * math.cos(lat) * math.cos(lon),
                     (n + altitude) * math.cos(lat) * math.sin(lon),
                     (n * (1 - e2) + altitude) * math.sin(lat)])


def origin_from_yaml(path):
    try:
        params = yaml.safe_load(path.read_text(encoding="utf-8"))
    except yaml.YAMLError as exc:
        raise ValueError("invalid origin metadata: {}".format(path)) from exc
    if isinstance(params, dict):
        params = params.get("loose_vpr_fusion", params)
    if not isinstance(params, dict):
        raise ValueError("expected Fusion parameters in {}".format(path))
    effective = any(k.startswith("effective_map_origin_") for k in params)
    if not effective and path.name == "ros_parameters.yaml":
        return None
    if not effective and path.name == "live_enu_origin.yaml":
        raise ValueError("missing effective Fusion origin in {}".format(path))
    if not effective and params.get("gt_file_path"):
        # Fusion uses the first valid pose of its own GT, not necessarily --gt.
        reference = Path(params["gt_file_path"])
        if not reference.is_absolute():
            reference = path.parent / reference
        if not reference.is_file():
            raise ValueError("cannot verify original Fusion GT {}; supply --enu-origin "
                             "or --first-gt-origin".format(reference))
        with reference.open(encoding="utf-8") as stream:
            for line in stream:
                fields = line.split()
                if len(fields) < 8 or fields[0].startswith("#"):
                    continue
                try:
                    pose = np.asarray(fields[:8], dtype=float)
                except ValueError:
                    continue
                if (np.isfinite(pose).all() and np.linalg.norm(pose[1:4]) >= 1e6
                        and np.linalg.norm(pose[4:]) >= 0.5):
                    return pose[1:4], "first valid Fusion GT pose in {}".format(reference)
        # No valid ECEF-TUM record: Fusion falls back to its configured origin.
    prefix = "effective_map_origin_" if effective else "map_origin_"
    try:
        lat = float(params[prefix + "latitude_deg"])
        lon = float(params[prefix + "longitude_deg"])
        alt = float(params[prefix + "altitude_m"] if effective else
                    params.get(prefix + "altitude_m", 0.0))
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("incomplete or invalid ENU origin in {}".format(path)) from exc
    return wgs84_origin_ecef(lat, lon, alt), "{}: {} {}, {}, {} m".format(
        path, params.get("enu_origin_source", "configuration"), lat, lon, alt)


def resolve_origin(directory, first_position, enu_origin, fusion_config, first_gt_origin):
    if enu_origin is not None:
        return wgs84_origin_ecef(*enu_origin), "explicit lat/lon/height {}".format(enu_origin)
    if first_gt_origin:
        return first_position, "first GT position (explicit)"
    if fusion_config is not None:
        result = origin_from_yaml(fusion_config)
        if result is None:
            raise ValueError("no effective origin in {}".format(fusion_config))
        return result
    if directory is not None:
        for name in ("live_enu_origin.yaml", "ros_parameters.yaml"):
            path = directory / name
            if path.is_file():
                result = origin_from_yaml(path)
                if result is not None:
                    return result
        # Some older archives (including Jetson) have only the Fusion startup log.
        for name in ("fusion.log", "pipeline.log", "launch.log"):
            path = directory / name
            if not path.is_file():
                continue
            with path.open(encoding="utf-8", errors="replace") as stream:
                for line in stream:
                    match = re.search(r"ENU_origin=\(([^)]+)\)\s+source=(\w+)", line)
                    if match:
                        lat, lon, alt = map(float, match[1].split(","))
                        return wgs84_origin_ecef(lat, lon, alt), "{}: {} {}, {}, {} m".format(
                            path, match[2], lat, lon, alt)
        for name in ("runtime/fusion_config.yaml", "config/fusion_config.yaml", "fusion_config.yaml"):
            path = directory / name
            if path.is_file():
                return origin_from_yaml(path)
        print("warning: no Fusion origin metadata; assuming first GT position. "
              "Use --enu-origin for a different frame.", file=sys.stderr)
    return first_position, "first GT position (legacy fallback)"


def load_ground_truth(path, enu_origin_ecef=None, *, run_dir=None, enu_origin=None, fusion_config=None,
                      first_gt_origin=False):
    data = load_numeric_rows(path)
    timestamps = data[:, 0]
    positions = data[:, 1:4]
    is_ecef = np.median(np.linalg.norm(positions, axis=1)) > 1.0e6
    if is_ecef:
        if enu_origin_ecef is not None:
            origin = np.asarray(enu_origin_ecef, dtype=float)
            if origin.shape != (3,) or not np.isfinite(origin).all() or np.linalg.norm(origin) < 1e6:
                raise ValueError("invalid ECEF origin")
            source = "explicit ECEF origin {}".format(enu_origin_ecef)
        else:
            origin, source = resolve_origin(run_dir, positions[0], enu_origin,
                                            fusion_config, first_gt_origin)
        rotation_ecef_enu = ecef_origin_rotation(origin)
        positions = (rotation_ecef_enu @ (positions - origin).T).T
        coordinate_source = "ECEF to ENU; origin: " + source
    else:
        if enu_origin_ecef is not None:
            raise ValueError("--enu-origin-ecef requires ECEF ground truth")
        coordinate_source = "input local coordinates"
    timestamps, positions = sort_and_deduplicate(timestamps, positions)
    return timestamps, positions, coordinate_source


def load_tum_estimate(path):
    data = load_numeric_rows(path)
    timestamps, positions = sort_and_deduplicate(data[:, 0], data[:, 1:4])
    return timestamps, positions, "TUM trajectory"


def load_fusion_diagnostics(path, accepted_only):
    with path.open("r", encoding="utf-8") as stream:
        header_line = stream.readline().lstrip("# ").rstrip("\n")
        header = header_line.split("\t")
        required = {
            "timestamp",
            "matcher_status",
            "measurement_east_m",
            "measurement_north_m",
            "accepted",
        }
        if not required.issubset(header):
            raise ValueError("file is not a loose VPR Fusion diagnostics TSV")
        rows = []
        reader = csv.DictReader(stream, fieldnames=header, delimiter="\t")
        for row in reader:
            try:
                if int(row["matcher_status"]) != 1:
                    continue
                if accepted_only and int(row["accepted"]) != 1:
                    continue
                east = float(row["measurement_east_m"])
                north = float(row["measurement_north_m"])
                timestamp = float(row["timestamp"])
            except (TypeError, ValueError):
                continue
            if all(math.isfinite(value) for value in (timestamp, east, north)):
                rows.append((timestamp, east, north, 0.0))
    if len(rows) < 2:
        raise ValueError("diagnostics file contains fewer than two usable measurements")
    data = np.asarray(rows, dtype=np.float64)
    timestamps, positions = sort_and_deduplicate(data[:, 0], data[:, 1:4])
    mode = "accepted VPR measurements" if accepted_only else "valid VPR measurements"
    return timestamps, positions, mode


def detect_estimate_format(path):
    with path.open("r", encoding="utf-8") as stream:
        first_line = stream.readline()
    if "measurement_east_m" in first_line and "matcher_status" in first_line:
        return "diagnostics"
    return "tum"


def load_global_initialization_timestamp(path):
    with path.open("r", encoding="utf-8") as stream:
        header = stream.readline().lstrip("# ").rstrip("\n").split("\t")
        required = {"timestamp", "bootstrap_reason"}
        if not required.issubset(header):
            raise ValueError(
                "global-initialization diagnostics needs timestamp and "
                "bootstrap_reason columns: {}".format(path)
            )
        reader = csv.DictReader(stream, fieldnames=header, delimiter="\t")
        for row in reader:
            if row.get("bootstrap_reason") != "initialized":
                continue
            try:
                timestamp = float(row["timestamp"])
            except (TypeError, ValueError):
                continue
            if math.isfinite(timestamp):
                return timestamp
    raise ValueError("diagnostics contains no completed global initialization: {}".format(path))


def interpolate_positions(query_timestamps, reference_timestamps, reference_positions):
    result = np.empty((query_timestamps.size, reference_positions.shape[1]))
    for dimension in range(reference_positions.shape[1]):
        result[:, dimension] = np.interp(
            query_timestamps,
            reference_timestamps,
            reference_positions[:, dimension],
        )
    return result


def fit_planar_alignment(source, target, mode):
    if mode == "none":
        return source.copy(), 1.0, 0.0, np.zeros(2)
    source_mean = np.mean(source, axis=0)
    target_mean = np.mean(target, axis=0)
    source_centered = source - source_mean
    target_centered = target - target_mean
    u, singular_values, vt = np.linalg.svd(source_centered.T @ target_centered)
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0.0:
        vt[-1, :] *= -1.0
        rotation = vt.T @ u.T
    scale = 1.0
    if mode == "sim2":
        denominator = np.sum(source_centered * source_centered)
        if denominator <= 1.0e-12:
            raise ValueError("estimate trajectory has no baseline for Sim(2) alignment")
        scale = np.sum(singular_values) / denominator
    translation = target_mean - scale * (rotation @ source_mean)
    aligned = scale * (rotation @ source.T).T + translation
    yaw_deg = math.degrees(math.atan2(rotation[1, 0], rotation[0, 0]))
    return aligned, scale, yaw_deg, translation


def calculate_metrics(errors):
    norms = np.linalg.norm(errors, axis=1)
    return {
        "count": int(norms.size),
        "rmse": float(math.sqrt(np.mean(norms * norms))),
        "mean": float(np.mean(norms)),
        "median": float(np.median(norms)),
        "std": float(np.std(norms)),
        "min": float(np.min(norms)),
        "max": float(np.max(norms)),
        "p90": float(np.quantile(norms, 0.90)),
        "p95": float(np.quantile(norms, 0.95)),
    }


def evaluate(
    estimate_timestamps,
    estimate_positions,
    gt_timestamps,
    gt_positions,
    offset_sec,
    alignment,
):
    corrected_timestamps = estimate_timestamps + offset_sec
    valid = np.logical_and(
        corrected_timestamps >= gt_timestamps[0],
        corrected_timestamps <= gt_timestamps[-1],
    )
    if np.count_nonzero(valid) < 2:
        raise ValueError("fewer than two estimate samples overlap the ground truth")
    estimate_xy = estimate_positions[valid, :2]
    corrected_timestamps = corrected_timestamps[valid]
    gt_xy = interpolate_positions(corrected_timestamps, gt_timestamps, gt_positions[:, :2])
    aligned_xy, scale, yaw_deg, translation = fit_planar_alignment(
        estimate_xy, gt_xy, alignment
    )
    errors = aligned_xy - gt_xy
    metrics = calculate_metrics(errors)
    metrics.update(
        {
            "offset_sec": float(offset_sec),
            "scale": float(scale),
            "yaw_deg": float(yaw_deg),
            "translation_east_m": float(translation[0]),
            "translation_north_m": float(translation[1]),
            "first_timestamp": float(corrected_timestamps[0]),
            "last_timestamp": float(corrected_timestamps[-1]),
        }
    )

    gt_velocity = np.gradient(gt_positions[:, :2], gt_timestamps, axis=0)
    velocity = interpolate_positions(corrected_timestamps, gt_timestamps, gt_velocity)
    speed = np.linalg.norm(velocity, axis=1)
    moving = speed >= 0.5
    if np.count_nonzero(moving) >= 2:
        direction = velocity[moving] / speed[moving, np.newaxis]
        moving_errors = errors[moving]
        along = np.sum(moving_errors * direction, axis=1)
        cross = direction[:, 0] * moving_errors[:, 1] - direction[:, 1] * moving_errors[:, 0]
        moving_error_norm = np.linalg.norm(moving_errors, axis=1)
        if np.std(moving_error_norm) > 1.0e-12 and np.std(speed[moving]) > 1.0e-12:
            error_speed_correlation = float(
                np.corrcoef(moving_error_norm, speed[moving])[0, 1]
            )
        else:
            error_speed_correlation = float("nan")
        metrics.update(
            {
                "moving_count": int(np.count_nonzero(moving)),
                "mean_speed_mps": float(np.mean(speed[moving])),
                "along_mean_m": float(np.mean(along)),
                "along_rmse_m": float(math.sqrt(np.mean(along * along))),
                "cross_mean_m": float(np.mean(cross)),
                "cross_rmse_m": float(math.sqrt(np.mean(cross * cross))),
                "error_speed_correlation": error_speed_correlation,
            }
        )
    return metrics


def select_time_window(timestamps, positions, start_sec, end_sec, time_origin):
    if start_sec is None and end_sec is None:
        return timestamps, positions, None
    origin = timestamps[0] if time_origin is None else time_origin
    elapsed = timestamps - origin
    selected = np.ones(timestamps.size, dtype=bool)
    if start_sec is not None:
        selected &= elapsed >= start_sec
    if end_sec is not None:
        selected &= elapsed <= end_sec
    if np.count_nonzero(selected) < 2:
        raise ValueError("selected time window contains fewer than two estimate samples")
    return timestamps[selected], positions[selected], origin


def evaluate_vio_distance_windows(
    estimate_timestamps,
    estimate_positions,
    gt_timestamps,
    gt_positions,
    offset_sec,
    window_distance_m,
    step_distance_m,
    elapsed_origin,
):
    corrected_timestamps = estimate_timestamps + offset_sec
    valid = np.logical_and(
        corrected_timestamps >= gt_timestamps[0],
        corrected_timestamps <= gt_timestamps[-1],
    )
    corrected_timestamps = corrected_timestamps[valid]
    estimate_xy = estimate_positions[valid, :2]
    if corrected_timestamps.size < 2:
        return []
    gt_xy = interpolate_positions(
        corrected_timestamps, gt_timestamps, gt_positions[:, :2]
    )
    increments = np.linalg.norm(np.diff(gt_xy, axis=0), axis=1)
    cumulative_distance = np.concatenate(([0.0], np.cumsum(increments)))
    total_distance_m = float(cumulative_distance[-1])
    if total_distance_m + 1.0e-9 < window_distance_m:
        return []

    rows = []
    maximum_start_m = total_distance_m - window_distance_m
    start_distances = np.arange(
        0.0, maximum_start_m + 0.5 * step_distance_m, step_distance_m
    )
    for start_distance_m in start_distances:
        if start_distance_m > maximum_start_m + 1.0e-9:
            continue
        end_distance_m = start_distance_m + window_distance_m
        first = int(np.searchsorted(cumulative_distance, start_distance_m, side="left"))
        last = int(np.searchsorted(cumulative_distance, end_distance_m, side="left"))
        last = min(last, corrected_timestamps.size - 1)
        if last - first + 1 < 3:
            continue

        source = estimate_xy[first : last + 1]
        target = gt_xy[first : last + 1]
        se2_aligned, _, se2_yaw_deg, _ = fit_planar_alignment(source, target, "se2")
        sim2_aligned, sim2_scale, sim2_yaw_deg, _ = fit_planar_alignment(
            source, target, "sim2"
        )
        se2_metrics = calculate_metrics(se2_aligned - target)
        sim2_metrics = calculate_metrics(sim2_aligned - target)
        rows.append(
            {
                "start_timestamp": float(corrected_timestamps[first]),
                "end_timestamp": float(corrected_timestamps[last]),
                "start_sec": float(corrected_timestamps[first] - elapsed_origin),
                "end_sec": float(corrected_timestamps[last] - elapsed_origin),
                "start_distance_m": float(cumulative_distance[first]),
                "end_distance_m": float(cumulative_distance[last]),
                "distance_m": float(
                    cumulative_distance[last] - cumulative_distance[first]
                ),
                "sample_count": int(last - first + 1),
                "se2_rmse_m": se2_metrics["rmse"],
                "se2_p95_m": se2_metrics["p95"],
                "se2_yaw_deg": float(se2_yaw_deg),
                "sim2_rmse_m": sim2_metrics["rmse"],
                "sim2_p95_m": sim2_metrics["p95"],
                "sim2_scale": float(sim2_scale),
                "sim2_yaw_deg": float(sim2_yaw_deg),
            }
        )
    return rows


def print_vio_window_summary(rows, window_distance_m, step_distance_m):
    print(
        "\nVIO local scale windows: {:.1f} m window / {:.1f} m step".format(
            window_distance_m, step_distance_m
        )
    )
    if not rows:
        print("  no window has enough travelled distance")
        return
    scales = np.asarray([row["sim2_scale"] for row in rows])
    se2_rmse = np.asarray([row["se2_rmse_m"] for row in rows])
    sim2_rmse = np.asarray([row["sim2_rmse_m"] for row in rows])
    print("  window count              : {}".format(len(rows)))
    print(
        "  local Sim(2) scale        : median={:.6f}, p05/p95={:.6f}/{:.6f}, "
        "min/max={:.6f}/{:.6f}".format(
            np.median(scales),
            np.quantile(scales, 0.05),
            np.quantile(scales, 0.95),
            np.min(scales),
            np.max(scales),
        )
    )
    print(
        "  local SE(2) RMSE          : median={:.6f} m, p95={:.6f} m, max={:.6f} m".format(
            np.median(se2_rmse), np.quantile(se2_rmse, 0.95), np.max(se2_rmse)
        )
    )
    print(
        "  local Sim(2) RMSE         : median={:.6f} m, p95={:.6f} m, max={:.6f} m".format(
            np.median(sim2_rmse), np.quantile(sim2_rmse, 0.95), np.max(sim2_rmse)
        )
    )
    print("  worst metric-scale windows:")
    for row in sorted(rows, key=lambda item: item["se2_rmse_m"], reverse=True)[:5]:
        print(
            "    {start_sec:7.1f}..{end_sec:7.1f} s  "
            "SE2={se2_rmse_m:7.3f} m  Sim2={sim2_rmse_m:7.3f} m  "
            "scale={sim2_scale:.6f}".format(**row)
        )


def report_vio_baseline(
    args, gt_timestamps, gt_positions,
    window_start=None, window_end=None, window_origin=None,
):
    if args.vio is None:
        return
    if not args.vio.is_file():
        raise ValueError("VIO trajectory file does not exist: {}".format(args.vio))
    vio_timestamps, vio_positions, _ = load_tum_estimate(args.vio)
    original_origin = vio_timestamps[0] if args.time_origin is None else args.time_origin
    vio_timestamps, vio_positions, _ = select_time_window(
        vio_timestamps,
        vio_positions,
        window_start,
        window_end,
        window_origin,
    )
    print("\nVIO baseline: {}".format(args.vio))
    vio_se2 = evaluate(
        vio_timestamps,
        vio_positions,
        gt_timestamps,
        gt_positions,
        args.offset,
        "se2",
    )
    vio_sim2 = evaluate(
        vio_timestamps,
        vio_positions,
        gt_timestamps,
        gt_positions,
        args.offset,
        "sim2",
    )
    print_metrics("VIO metric SE(2)", vio_se2, "se2")
    print_metrics("VIO diagnostic Sim(2)", vio_sim2, "sim2")
    print(
        "  scale-related RMSE gap    : {:.6f} m".format(
            vio_se2["rmse"] - vio_sim2["rmse"]
        )
    )

    rows = evaluate_vio_distance_windows(
        vio_timestamps,
        vio_positions,
        gt_timestamps,
        gt_positions,
        args.offset,
        args.vio_window_distance_m,
        args.vio_window_step_m,
        original_origin + args.offset,
    )
    print_vio_window_summary(
        rows, args.vio_window_distance_m, args.vio_window_step_m
    )
    if args.save_vio_windows is not None:
        args.save_vio_windows.parent.mkdir(parents=True, exist_ok=True)
        if not rows:
            raise ValueError("cannot save VIO windows because no valid window exists")
        with args.save_vio_windows.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(
                stream, fieldnames=list(rows[0].keys()), delimiter="\t"
            )
            writer.writeheader()
            writer.writerows(rows)
        print("\nSaved VIO windows: {}".format(args.save_vio_windows))


def print_metrics(title, metrics, alignment):
    print("\n{}".format(title))
    print("  offset added to estimate : {:+.6f} s".format(metrics["offset_sec"]))
    print("  associated samples       : {}".format(metrics["count"]))
    print(
        "  corrected time span      : {:.6f} .. {:.6f}".format(
            metrics["first_timestamp"], metrics["last_timestamp"]
        )
    )
    print("  horizontal RMSE          : {:.6f} m".format(metrics["rmse"]))
    print("  mean / median            : {:.6f} / {:.6f} m".format(
        metrics["mean"], metrics["median"]
    ))
    print("  std / min / max          : {:.6f} / {:.6f} / {:.6f} m".format(
        metrics["std"], metrics["min"], metrics["max"]
    ))
    print("  p90 / p95                : {:.6f} / {:.6f} m".format(
        metrics["p90"], metrics["p95"]
    ))
    if alignment != "none":
        print(
            "  {} alignment        : scale={:.9f}, yaw={:+.6f} deg, "
            "translation=({:+.6f}, {:+.6f}) m".format(
                alignment.upper(), metrics["scale"], metrics["yaw_deg"],
                metrics["translation_east_m"], metrics["translation_north_m"]
            )
        )
    if "moving_count" in metrics:
        print(
            "  moving along mean/RMSE   : {:+.6f} / {:.6f} m".format(
                metrics["along_mean_m"], metrics["along_rmse_m"]
            )
        )
        print(
            "  moving cross mean/RMSE   : {:+.6f} / {:.6f} m".format(
                metrics["cross_mean_m"], metrics["cross_rmse_m"]
            )
        )
        print(
            "  mean speed / error corr. : {:.6f} m/s / {:+.6f}".format(
                metrics["mean_speed_mps"], metrics["error_speed_correlation"]
            )
        )


def parse_arguments():
    script_dir = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(
        description=(
            "Evaluate Fusion TUM output or raw VPR measurements against linearly "
            "interpolated GT. No nearest-neighbour samples are discarded."
        )
    )
    parser.add_argument(
        "--estimate",
        type=Path,
        default=script_dir / "loose_vpr_fusion_zhouzhi.txt",
        help="Fusion TUM trajectory or loose_vpr_diagnostics TSV",
    )
    parser.add_argument("--gt", type=Path, required=True)
    origin = parser.add_mutually_exclusive_group()
    origin.add_argument("--enu-origin-ecef", type=float, nargs=3, metavar=("X", "Y", "Z"),
                        help="Explicit Fusion origin in ECEF metres")
    origin.add_argument("--enu-origin", type=float, nargs=3, metavar=("LAT", "LON", "HEIGHT"),
                        help="Override ECEF GT origin: WGS84 degrees, degrees, ellipsoid metres")
    origin.add_argument("--fusion-config", type=Path,
                        help="Use this origin snapshot or Fusion YAML instead of auto-detection")
    origin.add_argument("--first-gt-origin", action="store_true",
                        help="Force the legacy first-position origin for ECEF GT")
    parser.add_argument(
        "--estimate-format",
        choices=("auto", "tum", "diagnostics"),
        default="auto",
    )
    parser.add_argument(
        "--accepted-only",
        action="store_true",
        help="For diagnostics input, evaluate only measurements accepted by Fusion",
    )
    parser.add_argument(
        "--offset",
        type=float,
        default=0.0,
        help="Seconds added to estimate timestamps before GT interpolation",
    )
    parser.add_argument(
        "--scan",
        nargs=3,
        type=float,
        metavar=("MIN", "MAX", "STEP"),
        help="Scan timestamp offsets and report the minimum horizontal RMSE",
    )
    parser.add_argument(
        "--save-scan",
        type=Path,
        help="Optional TSV path for all scanned offsets and metrics",
    )
    parser.add_argument(
        "--align",
        choices=("none", "se2", "sim2"),
        default="none",
        help="Planar alignment; keep 'none' for Fusion/VPR absolute ENU evaluation",
    )
    parser.add_argument(
        "--after-global-init",
        type=Path,
        metavar="DIAGNOSTICS",
        help=(
            "Evaluate only after the first bootstrap_reason=initialized row "
            "in the supplied Fusion diagnostics TSV. This trims the "
            "pre-initialization interval; it does not spatially align the trajectory."
        ),
    )
    parser.add_argument(
        "--start",
        type=float,
        help="Window start in seconds relative to --time-origin",
    )
    parser.add_argument(
        "--end",
        type=float,
        help="Window end in seconds relative to --time-origin",
    )
    parser.add_argument(
        "--time-origin",
        type=float,
        help="Unix timestamp used by --start/--end; defaults to first estimate timestamp",
    )
    parser.add_argument(
        "--vio",
        nargs="?",
        type=Path,
        const=script_dir / "vins_result_no_loop.txt",
        help=(
            "Also evaluate a companion VIO TUM trajectory with SE(2), Sim(2), "
            "and fixed-distance local scale windows; omit PATH to use the current output"
        ),
    )
    parser.add_argument(
        "--vio-window-distance-m",
        type=float,
        default=150.0,
        help="Travelled GT distance covered by each local VIO scale window",
    )
    parser.add_argument(
        "--vio-window-step-m",
        type=float,
        default=50.0,
        help="Travelled GT distance between consecutive local VIO windows",
    )
    parser.add_argument(
        "--save-vio-windows",
        type=Path,
        help="Optional TSV path for local VIO scale-window metrics",
    )
    return parser.parse_args()


def main():
    args = parse_arguments()
    if not args.estimate.is_file():
        raise ValueError("estimate file does not exist: {}".format(args.estimate))
    if not args.gt.is_file():
        raise ValueError("ground-truth file does not exist: {}".format(args.gt))
    if args.after_global_init is not None and not args.after_global_init.is_file():
        raise ValueError(
            "global-initialization diagnostics does not exist: {}".format(
                args.after_global_init
            )
        )
    if args.start is not None and args.end is not None and args.start > args.end:
        raise ValueError("--start must not exceed --end")
    if args.vio_window_distance_m <= 0.0 or args.vio_window_step_m <= 0.0:
        raise ValueError("VIO window distance and step must both be positive")
    if args.save_vio_windows is not None and args.vio is None:
        raise ValueError("--save-vio-windows requires --vio")

    estimate_format = args.estimate_format
    if estimate_format == "auto":
        estimate_format = detect_estimate_format(args.estimate)
    if estimate_format == "diagnostics":
        estimate_timestamps, estimate_positions, estimate_description = (
            load_fusion_diagnostics(args.estimate, args.accepted_only)
        )
    else:
        estimate_timestamps, estimate_positions, estimate_description = load_tum_estimate(
            args.estimate
        )
    gt_timestamps, gt_positions, gt_description = load_ground_truth(
        args.gt, enu_origin_ecef=args.enu_origin_ecef, run_dir=args.estimate.parent, enu_origin=args.enu_origin,
        fusion_config=args.fusion_config, first_gt_origin=args.first_gt_origin,
    )
    global_init_timestamp = None
    window_start = args.start
    window_end = args.end
    window_origin = args.time_origin
    if args.after_global_init is not None:
        global_init_timestamp = load_global_initialization_timestamp(
            args.after_global_init
        )
        if window_origin is None:
            window_origin = global_init_timestamp
        if window_start is None:
            window_start = 0.0
    estimate_timestamps, estimate_positions, selected_origin = select_time_window(
        estimate_timestamps,
        estimate_positions,
        window_start,
        window_end,
        window_origin,
    )

    print("Estimate : {} ({})".format(args.estimate, estimate_description))
    print("GT       : {} ({})".format(args.gt, gt_description))
    print("Alignment: {}".format(args.align))
    print("GT interpolation: linear at every corrected estimate timestamp")
    if global_init_timestamp is not None:
        print(
            "Evaluation start: completed global initialization at {:.9f} "
            "from {}".format(global_init_timestamp, args.after_global_init)
        )
    if selected_origin is not None:
        print(
            "Window   : {:.3f} .. {:.3f} s relative to {:.9f}".format(
                window_start if window_start is not None else float("-inf"),
                window_end if window_end is not None else float("inf"),
                selected_origin,
            )
        )

    requested = evaluate(
        estimate_timestamps,
        estimate_positions,
        gt_timestamps,
        gt_positions,
        args.offset,
        args.align,
    )
    print_metrics("Requested offset", requested, args.align)

    if args.scan is None:
        report_vio_baseline(
            args, gt_timestamps, gt_positions,
            window_start, window_end, window_origin,
        )
        return
    scan_min, scan_max, scan_step = args.scan
    if scan_step <= 0.0 or scan_min > scan_max:
        raise ValueError("--scan requires MIN <= MAX and STEP > 0")
    common_support = np.logical_and(
        estimate_timestamps + scan_min >= gt_timestamps[0],
        estimate_timestamps + scan_max <= gt_timestamps[-1],
    )
    if np.count_nonzero(common_support) < 2:
        raise ValueError("scan range leaves fewer than two common-support samples")
    scan_timestamps = estimate_timestamps[common_support]
    scan_positions = estimate_positions[common_support]
    offsets = np.arange(scan_min, scan_max + 0.5 * scan_step, scan_step)
    results = [
        evaluate(
            scan_timestamps,
            scan_positions,
            gt_timestamps,
            gt_positions,
            float(offset),
            args.align,
        )
        for offset in offsets
    ]
    best = min(results, key=lambda result: result["rmse"])
    scan_reference = evaluate(
        scan_timestamps,
        scan_positions,
        gt_timestamps,
        gt_positions,
        args.offset,
        args.align,
    )
    print_metrics("Best scanned offset", best, args.align)
    print(
        "  RMSE improvement          : {:.6f} m ({:.2f}%, common support)".format(
            scan_reference["rmse"] - best["rmse"],
            100.0 * (scan_reference["rmse"] - best["rmse"])
            / scan_reference["rmse"],
        )
    )
    print("\nBest scan candidates:")
    for result in sorted(results, key=lambda item: item["rmse"])[:5]:
        print(
            "  {:+.6f} s  RMSE={:.6f} m  mean={:.6f} m".format(
                result["offset_sec"], result["rmse"], result["mean"]
            )
        )
    boundary_tolerance = 0.5 * scan_step + 1.0e-12
    if (
        abs(best["offset_sec"] - scan_min) <= boundary_tolerance
        or abs(best["offset_sec"] - scan_max) <= boundary_tolerance
    ):
        print(
            "\nWARNING: the best offset is on the scan boundary; expand the scan "
            "range before interpreting it."
        )

    if args.save_scan is not None:
        args.save_scan.parent.mkdir(parents=True, exist_ok=True)
        fieldnames = list(results[0].keys())
        with args.save_scan.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=fieldnames, delimiter="\t")
            writer.writeheader()
            writer.writerows(results)
        print("\nSaved scan: {}".format(args.save_scan))

    report_vio_baseline(
        args, gt_timestamps, gt_positions,
        window_start, window_end, window_origin,
    )


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError) as exception:
        print("error: {}".format(exception), file=sys.stderr)
        sys.exit(2)
