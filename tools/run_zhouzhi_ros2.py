#!/usr/bin/env python3
"""Replay Zhouzhi01 through the complete ROS2 pipeline without recording bags.

Source the ROS2, Ceres, OpenCV cv_bridge and workspace overlays before running.
The input bag is a native Humble-compatible metadata view of the original db3.
Only run configurations, text diagnostics and trajectories are created.
"""

import argparse
import collections
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import statistics
import subprocess
import time

os.environ.setdefault("ROS_DOMAIN_ID", "92")
os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")

import rclpy
from rcl_interfaces.srv import GetParameters
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud
from std_msgs.msg import Bool
from vpr_loose_msgs.msg import (
    LooseVprFusionStatus, LooseVprMeasurement, LooseVprQuery, LooseVprRetrieval,
)
import yaml

REPO = Path(__file__).resolve().parents[1]
GIB = 1024 ** 3


def resources(path):
    with open("/proc/meminfo") as stream:
        ram = next(int(line.split()[1]) * 1024 for line in stream
                   if line.startswith("MemAvailable:"))
    return ram / GIB, shutil.disk_usage(path).free / GIB


def stamp(message):
    return message.header.stamp.sec + message.header.stamp.nanosec / 1e9


def stop(process):
    if process is None or process.poll() is not None:
        return
    # Signal launch once; launch forwards signals to its own children.
    for sig, timeout in ((signal.SIGINT, 20), (signal.SIGTERM, 8), (signal.SIGKILL, 3)):
        try:
            process.send_signal(sig)
            process.wait(timeout=timeout)
            return
        except subprocess.TimeoutExpired:
            pass
        except ProcessLookupError:
            return


def prepare_configs(args):
    config_dir = args.run_dir / "config"
    config_dir.mkdir()
    source = REPO / "config/zhouzhi/Zhouzhi01"
    vins = (source / "vins_config.yaml").read_text()
    (config_dir / "vins_config.yaml").write_text(re.sub(
        r'^output_path:.*$', f'output_path: "{args.run_dir / "vio"}"',
        vins, flags=re.MULTILINE))
    (args.run_dir / "vio").mkdir()
    runtime = yaml.safe_load((args.map_dir / "runtime_paths.yaml").read_text())
    for name in ("query", "vpr", "matcher", "fusion"):
        config = yaml.safe_load((source / (name + "_config.yaml")).read_text())
        for key, value in config.items():
            if isinstance(value, str) and "/output/" in value:
                config[key] = str(args.run_dir / Path(value).name)
        config["use_sim_time"] = True
        if name == "query":
            config["vins_config_file"] = str(config_dir / "vins_config.yaml")
        elif name == "vpr":
            config.update(database_id=runtime["database_id"],
                          database_manifest=runtime["database_manifest"],
                          dino_engine_file=str(args.models / "dino_fp32.engine"))
        elif name == "matcher":
            config.update({key: runtime[key] for key in
                           ("database_id", "satellite_cache_index", "satellite_metadata")})
            config.update(
                superpoint_engine=str(args.models / "superpoint_fp16.engine"),
                superpoint_onnx=str(args.models / "superpoint_v1_sim_int32_trt10_dynamic_shape_int32.onnx"),
                lightglue_engine=str(args.models / "lightglue_fp16.engine"),
                lightglue_onnx=str(REPO / "weights/lightglue/superpoint_lightglue.onnx"))
        elif name == "fusion":
            config["gt_file_path"] = str(args.groundtruth or
                args.run_dir / "groundtruth_not_provided.txt")
        (config_dir / (name + "_config.yaml")).write_text(yaml.safe_dump(config, sort_keys=False))
    return config_dir


class Monitor:
    def __init__(self, node):
        self.counts = collections.Counter()
        self.first, self.last = {}, {}
        self.measurement_status, self.fusion_states, self.fusion_events = (
            collections.Counter(), collections.Counter(), collections.Counter())
        self.processing = collections.defaultdict(list)
        self.nonfinite_odometry = 0
        self.clock = None
        self.last_status = None
        self.subscriptions = []
        for topic, cls, key in (
            ("/feature_tracker/feature", PointCloud, "features"),
            ("/vins_estimator/odometry", Odometry, "vio_odometry"),
            ("/loose_vpr/query", LooseVprQuery, "query"),
            ("/loose_vpr/retrieval", LooseVprRetrieval, "retrieval"),
            ("/loose_vpr/measurement", LooseVprMeasurement, "measurement"),
            ("/loose_vpr/fusion/status", LooseVprFusionStatus, "fusion_status"),
            ("/loose_vpr/fusion/odometry", Odometry, "fusion_public"),
            ("/loose_vpr/fusion/internal_odometry", Odometry, "fusion_internal"),
        ):
            self.subscriptions.append(node.create_subscription(
                cls, topic, lambda message, k=key: self.receive(k, message), 10))
        self.subscriptions.extend([
            node.create_subscription(Clock, "/clock", self.tick, qos_profile_sensor_data),
            node.create_subscription(Bool, "/vins_estimator/restart", self.restart, 10),
        ])

    def tick(self, message):
        self.clock = message.clock.sec + message.clock.nanosec / 1e9

    def restart(self, message):
        if message.data:
            self.counts["vio_restart"] += 1

    def receive(self, key, message):
        self.counts[key] += 1
        self.first.setdefault(key, stamp(message))
        self.last[key] = stamp(message)
        if isinstance(message, LooseVprMeasurement):
            self.measurement_status[message.status] += 1
        if isinstance(message, LooseVprFusionStatus):
            self.fusion_states[message.state] += 1
            self.fusion_events[message.event] += 1
            self.last_status = dict(
                state=message.state, event=message.event, event_detail=message.event_detail,
                accepted=message.accepted_measurement_count, rejected=message.rejected_measurement_count,
                vio_epoch=message.vio_epoch, scale=message.vio_translation_scale)
        if hasattr(message, "processing_time"):
            self.processing[key].append(message.processing_time.sec + message.processing_time.nanosec / 1e9)
        if isinstance(message, Odometry):
            p, q = message.pose.pose.position, message.pose.pose.orientation
            if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
                self.nonfinite_odometry += 1


def sim_time(node, name):
    client = node.create_client(GetParameters, f"/{name}/get_parameters")
    try:
        if not client.wait_for_service(timeout_sec=10):
            raise RuntimeError(f"no parameter service for {name}")
        request = GetParameters.Request()
        request.names = ["use_sim_time"]
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10)
        if not future.done() or future.result() is None:
            raise RuntimeError(f"cannot query use_sim_time for {name}")
        return future.result().values[0].bool_value
    finally:
        node.destroy_client(client)


def run(args):
    args.run_dir.mkdir(parents=True, exist_ok=False)
    config_dir = prepare_configs(args)
    node = rclpy.create_node("zhouzhi_full_pipeline_monitor")
    monitor = Monitor(node)
    processes, handles = [], []
    minimum_ram, minimum_disk = resources(args.run_dir)
    result = {"scope": "complete VIO-Query-Retrieval-Matcher-Fusion",
              "bag": str(args.bag), "map": str(args.map_dir), "rate": args.rate,
              "groundtruth": str(args.groundtruth) if args.groundtruth else None,
              "bounded_duration_s": args.duration or None,
              "configuration": str(config_dir)}

    def start(command, filename):
        handle = (args.run_dir / filename).open("w")
        handles.append(handle)
        process = subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        processes.append(process)
        return process

    launch = player = None
    try:
        launch = start(["ros2", "launch", "vins_vpr_config", "pipeline.launch.py",
                        "dataset:=zhouzhi", "sequence:=Zhouzhi01", f"config_dir:={config_dir}",
                        "republish_compressed:=true", "use_sim_time:=true"], "launch.log")
        expected = {"feature_tracker", "vins_estimator", "compressed_image_republisher",
                    "loose_vpr_query", "loose_vpr_retrieval", "loose_vpr_matcher", "loose_vpr_fusion"}
        deadline = time.monotonic() + 90
        while not expected.issubset(set(node.get_node_names())):
            rclpy.spin_once(node, timeout_sec=0.1)
            if launch.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("pipeline nodes failed to become ready; inspect launch.log")
        result["use_sim_time"] = {name: sim_time(node, name) for name in sorted(expected)}
        if not all(result["use_sim_time"].values()):
            raise RuntimeError("a pipeline node is not using simulated time")
        # Give discovery time after loading all models and services.
        until = time.monotonic() + 3
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.1)
        player = start(["ros2", "bag", "play", str(args.bag), "--clock", "100",
                        "-r", str(args.rate), "--disable-keyboard-controls",
                        "--read-ahead-queue-size", "300", "--delay", "2"], "play.log")
        started = last_report = last_resource = time.monotonic()
        while player.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.03)
            now = time.monotonic()
            if launch.poll() is not None:
                raise RuntimeError("pipeline launch exited during replay")
            if now - last_resource >= 2:
                ram, disk = resources(args.run_dir)
                minimum_ram, minimum_disk = min(ram, minimum_ram), min(disk, minimum_disk)
                if ram < 3 or disk < 5:
                    raise RuntimeError("resource reserve reached")
                last_resource = now
            if now - last_report >= 30:
                print(json.dumps({"elapsed_s": round(now-started), "clock": monitor.clock,
                                  "counts": dict(monitor.counts),
                                  "measurement_status": dict(monitor.measurement_status),
                                  "fusion": monitor.last_status,
                                  "min_ram_gib": minimum_ram, "min_disk_gib": minimum_disk}), flush=True)
                last_report = now
                if "process has died" in (args.run_dir / "launch.log").read_text(errors="replace"):
                    raise RuntimeError("a pipeline child died during replay")
            if args.duration and now - started >= args.duration:
                result["end_of_bag"] = False
                break
            if now - started > 2400 / args.rate + 120:
                raise RuntimeError("full playback exceeded watchdog deadline")
        else:
            result["end_of_bag"] = player.returncode == 0
            if player.returncode:
                raise RuntimeError(f"bag player failed: {player.returncode}")
        result["replay_wall_s"] = time.monotonic() - started
        stop(player)
        until = time.monotonic() + 15
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.1)
    except Exception as error:
        result["error"] = repr(error)
    finally:
        for process in reversed(processes):
            stop(process)
        for handle in handles:
            handle.close()
        result.update(counts=dict(monitor.counts), first_stamp=monitor.first,
                      last_stamp=monitor.last, clock_end=monitor.clock,
                      measurement_status=dict(monitor.measurement_status),
                      fusion_states=dict(monitor.fusion_states), fusion_events=dict(monitor.fusion_events),
                      final_fusion_status=monitor.last_status,
                      nonfinite_odometry=monitor.nonfinite_odometry,
                      min_available_ram_gib=minimum_ram, min_free_disk_gib=minimum_disk,
                      returncodes={"launch": launch.returncode if launch else None,
                                   "player": player.returncode if player else None})
        result["processing_s"] = {
            key: {"median": statistics.median(values), "max": max(values)}
            for key, values in monitor.processing.items() if values}
        launch_text = (args.run_dir / "launch.log").read_text(errors="replace")
        result.update(initializations=launch_text.count("Initialization finish!"),
                      failure_detection=launch_text.count("failure detection!"),
                      process_deaths=launch_text.count("process has died"),
                      clean_children=launch_text.count("process has finished cleanly"))
        play_log = args.run_dir / "play.log"
        result["player_queue_starvation"] = play_log.read_text(errors="replace").count("queue starved") if play_log.exists() else None
        (args.run_dir / "result.json").write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result, indent=2), flush=True)
        node.destroy_node()
    return int("error" in result or result.get("process_deaths", 0) > 0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-dir", type=Path, required=True)
    parser.add_argument("--bag", type=Path, required=True)
    parser.add_argument("--map-dir", type=Path, required=True)
    parser.add_argument("--models", type=Path, required=True)
    parser.add_argument("--groundtruth", type=Path)
    parser.add_argument("--rate", type=float, default=1)
    parser.add_argument("--duration", type=float, default=0, help="0: replay the complete bag")
    args = parser.parse_args()
    if args.rate <= 0 or args.duration < 0:
        parser.error("rate must be positive and duration nonnegative")
    for key in ("bag", "map_dir", "models", "run_dir"):
        setattr(args, key, getattr(args, key).expanduser().resolve())
    if args.groundtruth and not args.groundtruth.is_file():
        parser.error("groundtruth file does not exist")
    rclpy.init()
    try:
        return run(args)
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
