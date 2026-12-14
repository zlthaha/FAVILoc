#!/usr/bin/env python3
"""One-shot ROS entry point for the satellite database preparation pipeline."""

import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
import uuid

import rospkg
import rospy
import yaml
from roslaunch.substitution_args import resolve_args

SOURCE = Path(__file__).resolve().parents[1] / "src"
if SOURCE.is_dir():
    sys.path.insert(0, str(SOURCE))

from loose_vpr_preprocessor.pipeline import build_tiles, validate_outputs


def resolve_path(value, root):
    value = os.path.expandvars(os.path.expanduser(resolve_args(str(value))))
    path = Path(value)
    return (path if path.is_absolute() else root / path).resolve()


def run_command(command, environment=None):
    rospy.loginfo("Running: %s", " ".join(str(arg) for arg in command))
    process = subprocess.Popen([str(arg) for arg in command], env=environment)
    try:
        while True:
            try:
                code = process.wait(timeout=0.5)
                if code:
                    raise subprocess.CalledProcessError(code, command)
                return
            except subprocess.TimeoutExpired:
                if rospy.is_shutdown():
                    raise KeyboardInterrupt("preprocessing cancelled")
    finally:
        if process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


def main():
    rospy.init_node("loose_vpr_preprocessor", disable_signals=False)
    packages = rospkg.RosPack()
    root = Path(packages.get_path("vins_vpr_config")).resolve().parent
    config_path = Path(resolve_args(rospy.get_param("~config"))).expanduser().resolve()
    with config_path.open() as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise ValueError("config must be a YAML mapping")
    for key in ("satellite_image", "database_id", "crop_size_m", "output_dir", "dino", "superpoint"):
        if key not in config:
            raise ValueError("missing configuration key: " + key)
    if not str(config["database_id"]).strip():
        raise ValueError("database_id must not be empty")
    config["satellite_image"] = str(resolve_path(
        rospy.get_param("~satellite_image", "") or config["satellite_image"], root))
    output = resolve_path(rospy.get_param("~output_override", "") or config["output_dir"], root)
    generated_root = root / "map_database"
    if (generated_root.resolve() not in output.parents
            and not rospy.get_param("~allow_external_output", False)):
        raise ValueError("output_dir must be under repository map_database/ unless allow_external_output is enabled")
    if output.exists():
        raise FileExistsError("output already exists; choose a new output_dir: " + str(output))
    if not Path(config["satellite_image"]).is_file():
        raise FileNotFoundError(config["satellite_image"])

    # GIS imports can prepend Conda libraries to LD_LIBRARY_PATH. Keep native
    # ROS binaries on their original system GDAL/PROJ libraries; mixing them
    # with Conda's PROJ can abort during shared-library teardown.
    native_environment = os.environ.copy()
    # Check the environment before starting a potentially large crop job.
    import cv2  # noqa: F401
    import rasterio  # noqa: F401
    import pyproj  # noqa: F401
    import torch
    import tensorrt  # noqa: F401
    from PIL import Image  # noqa: F401
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA is unavailable in the configured Python interpreter")
    dino = config["dino"]
    sp = config["superpoint"]
    for section, keys in ((dino, ("engine", "checkpoint", "vocabulary")),
                          (sp, ("onnx", "engine"))):
        for key in keys:
            if section.get(key):
                section[key] = str(resolve_path(section[key], root))
    for section in (dino, sp):
        engine = Path(section["engine"])
        if root not in engine.parents:
            raise ValueError("generated engine paths must stay inside this repository")
        engine.parent.mkdir(parents=True, exist_ok=True)
    if not Path(sp["engine"]).is_file() and not Path(sp["onnx"]).is_file():
        raise FileNotFoundError("SuperPoint ONNX not found: " + sp["onnx"])
    if dino.get("vocabulary") and not Path(dino["vocabulary"]).is_file():
        raise FileNotFoundError(dino["vocabulary"])
    for key, default in (("sample_step", 10), ("samples_per_image", 512), ("kmeans_iterations", 30)):
        if int(dino.get(key, default)) < 1:
            raise ValueError("dino." + key + " must be positive")

    builder_scripts = Path(packages.get_path("loose_vpr_preprocessor")) / "scripts"
    # Installed Catkin scripts live under lib/<package>, source scripts under scripts/.
    if not builder_scripts.is_dir():
        import roslib.packages
        build_database = Path(roslib.packages.find_node("loose_vpr_preprocessor", "build_retrieval_database.py")[0])
        build_engine = Path(roslib.packages.find_node("loose_vpr_preprocessor", "build_dino_engine.py")[0])
    else:
        build_database = builder_scripts / "build_retrieval_database.py"
        build_engine = builder_scripts / "build_dino_engine.py"
    import roslib.packages
    builders = roslib.packages.find_node("loose_vpr_preprocessor", "satellite_cache_builder")
    if not builders:
        raise RuntimeError("satellite_cache_builder is not built; build the Catkin workspace first")

    engine = Path(dino["engine"])
    if not engine.exists():
        if not dino.get("checkpoint") or not Path(dino["checkpoint"]).is_file():
            raise FileNotFoundError("DINO checkpoint is required to build a missing engine")
        run_command([sys.executable, build_engine, "--output", engine,
                     "--checkpoint", dino["checkpoint"]])
    # Verify encoder metadata/content identity using the production runtime before cropping.
    from vpr_loose_retrieval.dino.runtime import TensorRTKeys
    encoder = TensorRTKeys(engine)
    del encoder
    torch.cuda.empty_cache()

    output.parent.mkdir(parents=True, exist_ok=True)
    lock = output.parent / ("." + output.name + ".lock")
    descriptor = os.open(str(lock), os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o644)
    os.close(descriptor)
    staging = output.parent / ("." + output.name + ".building-" + uuid.uuid4().hex[:10])
    timings = {}
    started = time.monotonic()
    try:
        if output.exists():
            raise FileExistsError(str(output))
        staging.mkdir()
        config["output_dir"] = str(output)
        (staging / "resolved_config.yaml").write_text(yaml.safe_dump(config, sort_keys=False))
        shutil.copy2(str(config_path), str(staging / "input_config.yaml"))
        step_started = time.monotonic()
        rospy.loginfo("[1/4] Cropping georeferenced satellite tiles")
        manifest_path, manifest = build_tiles(config, staging)
        timings["crop_sec"] = time.monotonic() - step_started
        rospy.loginfo("Generated %d unique tiles", manifest["tile_count"])
        step_started = time.monotonic()
        rospy.loginfo("[2/4] Building DINO/VLAD database")
        command = [sys.executable, build_database, "--engine", engine,
                   "--tile-manifest", manifest_path, "--database-id", config["database_id"],
                   "--output-dir", staging / "retrieval",
                   "--sample-step", dino.get("sample_step", 10),
                   "--samples-per-image", dino.get("samples_per_image", 512),
                   "--kmeans-iterations", dino.get("kmeans_iterations", 30),
                   "--seed", dino.get("seed", 42)]
        if dino.get("vocabulary"):
            command.extend(["--vocabulary", dino["vocabulary"]])
        run_command(command)
        dino_manifest_path = staging / "retrieval" / "database_manifest.json"
        database = json.loads(dino_manifest_path.read_text())
        # Keep the database relocatable after atomic publication of the build directory.
        for record, tile in zip(database["tiles"], manifest["tiles"]):
            record["image_file"] = "../" + tile["image_file"]
        dino_manifest_path.write_text(json.dumps(database, indent=2) + "\n")
        timings["dino_sec"] = time.monotonic() - step_started
        step_started = time.monotonic()
        rospy.loginfo("[3/4] Extracting SuperPoint satellite caches")
        command = [builders[0], "--index=" + str(staging / "sat_feature_cache" / "index.yaml"),
                   "--superpoint-onnx=" + sp["onnx"], "--superpoint-engine=" + sp["engine"]]
        for key, default in (("max_keypoints", 512), ("keypoint_threshold", 0.004),
                             ("remove_borders", 4), ("resize_long_edge", 512)):
            command.append("--{}={}".format(key.replace("_", "-"), sp.get(key, default)))
        run_command(command, environment=native_environment)
        timings["superpoint_sec"] = time.monotonic() - step_started
        rospy.loginfo("[4/4] Validating shared tile IDs, descriptor rows, caches and georeferences")
        summary = validate_outputs(staging, manifest, dino_manifest_path)
        # Exercise the actual online C++ readers, not only Python format checks.
        run_command([builders[0], "--index=" + str(staging / "sat_feature_cache" / "index.yaml"),
                     "--validate-only=true", "--metadata=" + str(staging / "satellite_metadata.yaml")],
                    environment=native_environment)
        runtime = {
            "database_id": config["database_id"],
            "database_manifest": str(output / "retrieval" / "database_manifest.json"),
            "satellite_cache_index": str(output / "sat_feature_cache" / "index.yaml"),
            "satellite_metadata": str(output / "satellite_metadata.yaml"),
        }
        (staging / "runtime_paths.yaml").write_text(yaml.safe_dump(runtime, sort_keys=False))
        timings["total_sec"] = time.monotonic() - started
        summary.update(status="complete", timings=timings, runtime_paths=runtime,
                       dsm_used=False, source_config=str(config_path),
                       superpoint_parameters=sp, encoder_id=database["encoder_id"])
        (staging / "build_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        staging.rename(output)
        rospy.loginfo("Satellite database ready: %s", output)
        rospy.loginfo("Online configuration paths: %s", output / "runtime_paths.yaml")
    except BaseException:
        if staging.exists():
            rospy.logerr("Incomplete build retained for diagnosis: %s", staging)
        raise
    finally:
        lock.unlink()


if __name__ == "__main__":
    try:
        main()
    except (Exception, KeyboardInterrupt) as error:
        rospy.logfatal("Satellite preprocessing failed: %s", error)
        sys.exit(1)
