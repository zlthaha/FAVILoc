#!/usr/bin/env python3
"""Run the remaining full, real-time 1x VIO-VPR sequence validations.

Default mode is a read-only preflight. Pass --run to launch the complete ROS
pipeline and play each original sensor bag once at 1x, in sequence order.
"""

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
import xmlrpc.client

ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = ROOT.parent.parent
ARCHIVE_DEFAULT = WORKSPACE / "experiment_archive" / time.strftime("live1x_%Y%m%d_%H%M%S")
BRIDGE = ROOT / "tools/gpgga_to_navsatfix.py"
SCORER = ROOT / "tools/evaluate_loose_vpr.py"
FUSION_BINARY = WORKSPACE / "devel/lib/loose_vpr_fusion/loose_vpr_fusion_node"
PYTHON_VPR = Path(os.environ.get("VPR_PYTHON", shutil.which("python3") or "/usr/bin/python3"))
TENSORRT_LIB = Path(os.environ.get("TENSORRT_LIBRARY_DIR", "/usr/local/cuda/lib64"))
ROS_PYTHON = Path("/usr/bin/python3")
AERIALVL_ROOT = Path.home() / "Dataset/geoVINS/rosbag"
ZHOUZHI_ROOT = Path.home() / "Dataset/2026_01_16"
GNSS_BRIDGE_SEQUENCES = {"TD03", "TD07", "TD08"}
SEQUENCES = ("TD03", "TD07", "TD08", "TD10", "Zhouzhi01", "Zhouzhi02")


def sequence_info(sequence):
    if sequence.startswith("TD"):
        number = sequence[2:]
        folder = AERIALVL_ROOT / ("TD_" + number)
        bag_name = "TD_" + number + ("_processed.bag" if sequence == "TD08" else ".bag")
        return {
            "dataset": "aerialvl",
            "config": ROOT / "config/aerialvl" / sequence,
            "bag": folder / bag_name,
            "gt": folder / ("TD_" + number + "_ecef_tum.txt"),
            "image_topic": "/camera_array/cam0/image_raw/compressed",
            "imu_topic": "/imu/data",
            "republish_compressed": True,
        }
    number = "4" if sequence == "Zhouzhi01" else "9"
    base = ZHOUZHI_ROOT
    return {
        "dataset": "zhouzhi",
        "config": ROOT / "config/zhouzhi" / sequence,
        "bag": base / (number + ".bag"),
        "gt": base / "groundtruth" / number / "groundtruth/gt.txt",
        "image_topic": "/left_camera/image",
        "imu_topic": "/imu/data_raw",
        "republish_compressed": False,
    }


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary = tempfile.mkstemp(prefix=path.name + ".", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w") as stream:
            json.dump(value, stream, indent=2, ensure_ascii=False)
            stream.write("\n")
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def ros_environment():
    command = (
        "source /opt/ros/noetic/setup.bash && "
        "source " + shlex.quote(str(WORKSPACE / "devel/setup.bash")) + " && env -0"
    )
    raw = subprocess.check_output(["/bin/bash", "-lc", command])
    env = dict(item.decode().split("=", 1) for item in raw.split(b"\0") if item)
    return env


def bag_metadata(info, env):
    result = subprocess.run(
        ["rosbag", "info", "--yaml", str(info["bag"])],
        env=env,
        text=True,
        capture_output=True,
        check=True,
    )
    try:
        import yaml
    except ImportError as exc:
        raise RuntimeError("PyYAML is required to parse rosbag info --yaml") from exc
    data = yaml.safe_load(result.stdout)
    topics = {
        item["topic"]: {"type": item["type"], "messages": int(item["messages"])}
        for item in data.get("topics", [])
    }
    return {
        "path": str(info["bag"]),
        "size_bytes": info["bag"].stat().st_size,
        "start": float(data["start"]),
        "end": float(data["end"]),
        "duration_sec": float(data["duration"]),
        "messages": int(data["messages"]),
        "topics": topics,
    }


def validate_case(sequence, info, bag):
    for required in (info["config"], info["bag"], info["gt"]):
        if not required.exists():
            raise RuntimeError("Missing required input: " + str(required))
    modules = ("vins", "query", "vpr", "matcher", "fusion")
    for module in modules:
        path = info["config"] / (module + "_config.yaml")
        if not path.is_file():
            raise RuntimeError("Missing sequence config: " + str(path))
    if not FUSION_BINARY.is_file():
        raise RuntimeError("Fusion binary not found; build and source the workspace first")
    if not PYTHON_VPR.is_file() or not TENSORRT_LIB.is_dir():
        raise RuntimeError("Configured DINO/TensorRT runtime is missing")
    if not SCORER.is_file():
        raise RuntimeError("Evaluation script not found: " + str(SCORER))
    if sequence in GNSS_BRIDGE_SEQUENCES:
        if not BRIDGE.is_file():
            raise RuntimeError("GNSS GPGGA bridge is missing: " + str(BRIDGE))
        if "/gnss/data" not in bag["topics"]:
            raise RuntimeError(sequence + " uses GNSS-assisted initialization but bag has no /gnss/data")
    for topic in (info["image_topic"], info["imu_topic"]):
        if topic not in bag["topics"]:
            raise RuntimeError("Expected raw input topic not found in bag: " + topic)
    for module in ("vpr", "matcher"):
        config = (info["config"] / (module + "_config.yaml")).read_text()
        for rel in re.findall(r"\$\(find vins_vpr_config\)/\.\./([^\"' ]+)", config):
            if not (ROOT / rel).exists():
                raise RuntimeError("Missing configured model/database asset: " + str(ROOT / rel))


def preflight(sequence, info, archive_root, env, min_free_bytes):
    bag = bag_metadata(info, env)
    validate_case(sequence, info, bag)
    case = archive_root / sequence
    if case.exists():
        raise RuntimeError("Refusing to overwrite an existing run directory: " + str(case))
    usage = shutil.disk_usage(archive_root if archive_root.exists() else archive_root.parent)
    if usage.free < min_free_bytes:
        raise RuntimeError("Insufficient free disk space (need %.1f GiB, have %.1f GiB)" % (
            min_free_bytes / 1024**3, usage.free / 1024**3))
    config_hashes = {
        module: sha256(info["config"] / (module + "_config.yaml"))
        for module in ("vins", "query", "vpr", "matcher", "fusion")
    }
    return {
        "sequence": sequence,
        "dataset": info["dataset"],
        "bag": bag,
        "ground_truth": str(info["gt"]),
        "initialization_mode": read_initialization_mode(info["config"] / "vins_config.yaml"),
        "gnss_bridge": sequence in GNSS_BRIDGE_SEQUENCES,
        "config_dir": str(info["config"]),
        "config_sha256": config_hashes,
        "case_dir": str(case),
        "free_disk_gib": round(usage.free / 1024**3, 1),
    }


def read_initialization_mode(path):
    text = Path(path).read_text()
    match = re.search(r"(?m)^\s*initialization_mode:\s*[\"']?([^\"'\s]+)", text)
    return match.group(1) if match else "legacy (implicit)"


def materialize_configs(sequence, info, case):
    runtime = case / "runtime"
    runtime.mkdir(parents=True, exist_ok=False)
    sources = {}
    config_root = str(ROOT / "config")
    for module in ("vins", "query", "vpr", "matcher", "fusion"):
        source = info["config"] / (module + "_config.yaml")
        text = source.read_text().replace("$(find vins_vpr_config)", config_root)
        sources[source.name] = {"path": str(source), "sha256": sha256(source)}
        if module == "vins":
            output = str(case / "vio") + "/"
            text, count = re.subn(r"(?m)^output_path:\s*[^\n]*$",
                                  "output_path: " + json.dumps(output), text)
            if count != 1:
                raise RuntimeError("Expected one VINS output_path in " + str(source))
        else:
            import yaml
            values = yaml.safe_load(text) or {}
            if not isinstance(values, dict):
                raise RuntimeError("Expected a YAML mapping in " + str(source))
            output_keys = {
                "query": ("preprocessing_diagnostics_file",),
                "vpr": ("diagnostics_file",),
                "matcher": ("candidate_diagnostics_file", "raw_match_diagnostics_file"),
                "fusion": ("fused_result_file", "internal_result_file", "diagnostics_file",
                           "pose_graph_optimization_audit_file"),
            }[module]
            for key in output_keys:
                if values.get(key):
                    values[key] = str(case / Path(values[key]).name)
            if module == "query":
                values["vins_config_file"] = str(runtime / "vins_config.yaml")
            text = yaml.safe_dump(values, sort_keys=False, allow_unicode=True)
        (runtime / source.name).write_text(text)
    if sequence in GNSS_BRIDGE_SEQUENCES:
        shutil.copy2(BRIDGE, runtime / "gpgga_to_navsatfix.py")
    return sources


def start_process(command, env, log_path, cwd=ROOT):
    log = Path(log_path).open("w")
    process = subprocess.Popen(command, cwd=str(cwd), env=env,
                               stdout=log, stderr=subprocess.STDOUT,
                               start_new_session=True)
    return process, log


def stop_process(process, timeout=12):
    if process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)


def wait_for_master(env, timeout=45):
    uri = env["ROS_MASTER_URI"]
    master = xmlrpc.client.ServerProxy(uri)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            if master.getPid("/remaining_live1x_runner")[0] == 1:
                return master
        except Exception:
            time.sleep(0.4)
    raise RuntimeError("ROS master did not start")


def wait_for_nodes(master, env, timeout=180):
    required = {"/feature_tracker", "/vins_estimator", "/loose_vpr_query",
                "/loose_vpr_retrieval", "/loose_vpr_matcher", "/loose_vpr_fusion"}
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            code, _, state = master.getSystemState("/remaining_live1x_runner")
            nodes = {node for section in state for _, names in section for node in names}
            if code == 1 and required.issubset(nodes):
                return sorted(required)
        except Exception:
            pass
        time.sleep(1)
    raise RuntimeError("Pipeline nodes did not all become ready")


def run_clock(mode, stamp):
    import rospy
    from rosgraph_msgs.msg import Clock
    rospy.init_node("remaining_live1x_clock", anonymous=True)
    publisher = rospy.Publisher("/clock", Clock, queue_size=1, latch=True)
    began = time.monotonic()
    while not rospy.is_shutdown():
        value = stamp if mode == "prime" else stamp + time.monotonic() - began
        publisher.publish(Clock(clock=rospy.Time.from_sec(value)))
        time.sleep(0.05 if mode == "prime" else 0.02)


def collect_telemetry(case, info, bag):
    import rospy
    import roslib.message
    from nav_msgs.msg import Odometry
    from vpr_loose_msgs.msg import LooseVprMeasurement, LooseVprQuery, LooseVprRetrieval

    sequence = json.loads((case / "manifest.json").read_text())["sequence"]
    seq_info = sequence_info(sequence)
    raw_topics = {
        seq_info["imu_topic"]: bag["topics"][seq_info["imu_topic"]]["type"],
        seq_info["image_topic"]: bag["topics"][seq_info["image_topic"]]["type"],
    }
    subscriptions = [
        (seq_info["imu_topic"], raw_topics[seq_info["imu_topic"]]),
        (seq_info["image_topic"], raw_topics[seq_info["image_topic"]]),
        ("/vins_estimator/odometry", Odometry),
        ("/loose_vpr/query", LooseVprQuery),
        ("/loose_vpr/retrieval", LooseVprRetrieval),
        ("/loose_vpr/measurement", LooseVprMeasurement),
        ("/loose_vpr/fusion/internal_odometry", Odometry),
        ("/loose_vpr/fusion/odometry", Odometry),
    ]
    rospy.init_node("remaining_live1x_recorder", anonymous=True)
    lock = threading.Lock()
    state = {"counts": {}, "first": {}, "last": {}, "last_wall": {},
             "latest_query": None, "latest_retrieval": None, "latest_measurement": None}

    def callback(message, topic):
        stamp = message.header.stamp.to_sec() if hasattr(message, "header") else 0.0
        now = time.monotonic()
        with lock:
            state["counts"][topic] = state["counts"].get(topic, 0) + 1
            state["first"].setdefault(topic, stamp)
            state["last"][topic] = stamp
            state["last_wall"][topic] = now
            if topic == "/loose_vpr/query":
                state["latest_query"] = {
                    "timestamp": stamp, "vio_epoch": int(message.vio_epoch),
                    "query_id": int(message.query_id),
                }
            elif topic == "/loose_vpr/retrieval":
                state["latest_retrieval"] = {
                    "timestamp": stamp, "vio_epoch": int(message.vio_epoch),
                    "query_id": int(message.query_id),
                }
            elif topic == "/loose_vpr/measurement":
                state["latest_measurement"] = {
                    "timestamp": stamp, "vio_epoch": int(message.vio_epoch),
                    "query_id": int(message.query_id),
                }

    subscribers = []
    for topic, message_type in subscriptions:
        if isinstance(message_type, str):
            message_type = roslib.message.get_message_class(message_type)
            if message_type is None:
                raise RuntimeError("Cannot load ROS message type for " + topic)
        subscribers.append(rospy.Subscriber(topic, message_type, callback,
            callback_args=topic, queue_size=4000 if topic == seq_info["imu_topic"] else 1000,
            buff_size=64 * 1024 * 1024))
    (case / "recorder.ready").write_text("subscriptions registered\n")
    telemetry = case / "telemetry_counts.json"
    try:
        while not rospy.is_shutdown():
            with lock:
                snapshot = json.loads(json.dumps(state))
            query = snapshot["latest_query"]
            retrieval = snapshot["latest_retrieval"]
            measurement = snapshot["latest_measurement"]
            snapshot["latest_query_completed"] = bool(query and retrieval and measurement and
                query["vio_epoch"] == retrieval["vio_epoch"] and
                query["query_id"] == retrieval["query_id"] and
                query["vio_epoch"] == measurement["vio_epoch"] and
                query["query_id"] == measurement["query_id"] and
                abs(query["timestamp"] - measurement["timestamp"]) < 1e-6)
            write_json(telemetry, snapshot)
            time.sleep(1)
    finally:
        for subscriber in subscribers:
            subscriber.unregister()
        with lock:
            snapshot = json.loads(json.dumps(state))
        write_json(telemetry, snapshot)


def execute_case(args, plan, info, env):
    sequence = plan["sequence"]
    case = Path(plan["case_dir"])
    if case.exists():
        raise RuntimeError("Refusing to overwrite run directory: " + str(case))
    case.mkdir(parents=True, exist_ok=False)
    (case / "vio").mkdir()
    (case / "ros_home/log").mkdir(parents=True)
    sources = materialize_configs(sequence, info, case)
    bag = plan["bag"]
    runtime_files = sorted((case / "runtime").glob("*.yaml"))
    manifest = {
        "sequence": sequence, "dataset": info["dataset"], "status": "prepared",
        "original_sensor_bag": True, "full_pipeline_online": True,
        "playback_rate": 1.0, "bag": bag, "ground_truth": str(info["gt"]),
        "configuration_sources": sources,
        "runtime_configuration_sha256": {p.name: sha256(p) for p in runtime_files},
        "fusion_binary": str(FUSION_BINARY), "fusion_binary_sha256": sha256(FUSION_BINARY),
        "git_head": subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
        "git_status": subprocess.check_output(["git", "status", "--short"], cwd=ROOT, text=True),
        "started_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "playback_command": ["rosbag", "play", "--clock", "--quiet", "-r", "1.0", str(info["bag"])],
    }
    write_json(case / "bag_metadata.json", bag)
    write_json(case / "manifest.json", manifest)

    port = args.port
    ros_env = env.copy()
    ros_env.update({
        "ROS_MASTER_URI": "http://127.0.0.1:%d" % port,
        "ROS_IP": "127.0.0.1",
        "ROS_HOME": str(case / "ros_home"),
        "ROS_LOG_DIR": str(case / "ros_home/log"),
        "VINS_DIAGNOSTICS_PATH": str(case / "vins_optimization.tsv"),
    })
    ros_env.pop("ROS_HOSTNAME", None)
    processes, streams = [], []

    def start(command, name, custom_env=None):
        process, stream = start_process(command, custom_env or ros_env, case / (name + ".log"))
        processes.append(process)
        streams.append(stream)
        return process

    try:
        with socket.socket() as sock:
            if sock.connect_ex(("127.0.0.1", port)) == 0:
                raise RuntimeError("ROS master port already occupied: %d" % port)
        start(["roscore", "-p", str(port)], "roscore")
        master = wait_for_master(ros_env)
        master.setParam("/remaining_live1x_runner", "/use_sim_time", True)
        clock = start([str(ROS_PYTHON), str(Path(__file__).resolve()), "--clock-mode", "prime",
                       "--clock-stamp", str(bag["start"])], "startup_clock")
        time.sleep(1)
        pipeline = ["roslaunch", "vins_vpr_config", "pipeline.launch",
            "dataset:=" + info["dataset"], "sequence:=" + sequence,
            "config_dir:=" + str(case / "runtime"),
            "republish_compressed:=" + ("true" if info["republish_compressed"] else "false"),
            "python_executable:=" + str(PYTHON_VPR),
            "tensorrt_library_dir:=" + str(TENSORRT_LIB)]
        launch = start(pipeline, "pipeline")
        if sequence in GNSS_BRIDGE_SEQUENCES:
            start([str(ROS_PYTHON), str(case / "runtime/gpgga_to_navsatfix.py")], "gnss_bridge")
        nodes = wait_for_nodes(master, ros_env)
        recorder = start([str(ROS_PYTHON), str(Path(__file__).resolve()), "--record",
                          str(case)], "telemetry")
        for _ in range(40):
            if (case / "recorder.ready").exists():
                break
            if recorder.poll() is not None:
                raise RuntimeError("Telemetry recorder exited before bag playback")
            time.sleep(0.25)
        else:
            raise RuntimeError("Telemetry recorder did not become ready")
        time.sleep(2)
        stop_process(clock)
        processes.remove(clock)
        playback = start(manifest["playback_command"], "bag_play")
        began = time.monotonic()
        manifest.update(status="running", ready_nodes=nodes, input_started_at=time.strftime("%Y-%m-%dT%H:%M:%S%z"))
        write_json(case / "manifest.json", manifest)
        next_report = 30.0
        while playback.poll() is None:
            elapsed = time.monotonic() - began
            if elapsed >= next_report:
                snapshot = json.loads((case / "telemetry_counts.json").read_text())
                print("PROGRESS", sequence, "wall_sec=%.0f" % elapsed,
                      "topics=" + json.dumps(snapshot.get("counts", {})), flush=True)
                next_report += 30
            if launch.poll() is not None:
                raise RuntimeError("Pipeline exited during sensor playback")
            if elapsed > bag["duration_sec"] + 180:
                raise RuntimeError("Playback exceeded 1x real-time budget")
            time.sleep(2)
        if playback.returncode != 0:
            raise RuntimeError("rosbag play exited with code %s" % playback.returncode)
        manifest.update(status="draining", playback_wall_sec=time.monotonic() - began,
                        bag_exit_code=playback.returncode)
        write_json(case / "manifest.json", manifest)
        drain_clock = start([str(ROS_PYTHON), str(Path(__file__).resolve()), "--clock-mode", "drain",
                             "--clock-stamp", str(bag["end"])], "drain_clock")
        drain_start = time.monotonic()
        snapshot = {}
        while time.monotonic() - drain_start < 90:
            time.sleep(1)
            snapshot = json.loads((case / "telemetry_counts.json").read_text())
            last_wall = snapshot.get("last_wall", {})
            idle = time.monotonic() - max(last_wall.get(topic, 0.0) for topic in
                ("/loose_vpr/query", "/loose_vpr/retrieval", "/loose_vpr/measurement"))
            if time.monotonic() - drain_start >= 12 and idle >= 3 and snapshot.get("latest_query_completed"):
                break
            if launch.poll() is not None:
                raise RuntimeError("Pipeline exited during asynchronous drain")
        stop_process(drain_clock)
        processes.remove(drain_clock)
        stop_process(recorder)
        processes.remove(recorder)
        counts = snapshot.get("counts", {})
        raw_topics = (info["imu_topic"], info["image_topic"])
        receive_counts = {topic: counts.get(topic, 0) for topic in raw_topics}
        expected_counts = {topic: bag["topics"][topic]["messages"] for topic in raw_topics}
        end_gaps = {}
        for name, topic in {
            "vio": "/vins_estimator/odometry",
            "internal": "/loose_vpr/fusion/internal_odometry",
            "public": "/loose_vpr/fusion/odometry",
        }.items():
            stamp = snapshot.get("last", {}).get(topic)
            end_gaps[name] = None if stamp is None else bag["end"] - float(stamp)
        incomplete = []
        for topic in raw_topics:
            if receive_counts[topic] != expected_counts[topic]:
                incomplete.append("received count mismatch for " + topic)
        for name, gap in end_gaps.items():
            if gap is None or gap > 5.0 or gap < -0.1:
                incomplete.append(name + " output does not reach bag end within 5 s")
        if not snapshot.get("latest_query_completed"):
            incomplete.append("last Query has no matching Retrieval and Measurement")
        manifest.update(
            status="incomplete" if incomplete else "complete",
            finished_at=time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            receive_counts=receive_counts, expected_raw_counts=expected_counts,
            output_end_gaps_sec=end_gaps,
            latest_query=snapshot.get("latest_query"),
            latest_retrieval=snapshot.get("latest_retrieval"),
            latest_query_measurement=snapshot.get("latest_measurement"),
            incomplete_reasons=incomplete,
        )
        write_json(case / "manifest.json", manifest)
        for path in ("fusion_public.txt", "fusion_internal.txt", "fusion_diagnostics.tsv"):
            if not (case / path).is_file():
                manifest["status"] = "incomplete"
                manifest.setdefault("incomplete_reasons", []).append("missing output: " + path)
        write_json(case / "manifest.json", manifest)
    except BaseException as exc:
        manifest.update(status="failed", error=repr(exc), finished_at=time.strftime("%Y-%m-%dT%H:%M:%S%z"))
        write_json(case / "manifest.json", manifest)
        raise
    finally:
        for process in reversed(processes):
            stop_process(process)
        for stream in streams:
            stream.close()

    scores = {}
    score_failures = []
    for label, estimate in (("public", case / "fusion_public.txt"),
                            ("internal", case / "fusion_internal.txt")):
        if estimate.is_file() and estimate.stat().st_size:
            command = [str(ROS_PYTHON), str(SCORER), "--estimate", str(estimate),
                       "--after-global-init", str(case / "fusion_diagnostics.tsv"),
                       "--gt", str(info["gt"]), "--offset", "0", "--align", "none"]
            result = subprocess.run(command, env=env, text=True, capture_output=True)
            (case / ("score_" + label + ".txt")).write_text(result.stdout + result.stderr)
            scores[label] = {"exit_code": result.returncode, "command": command}
            if result.returncode != 0:
                score_failures.append(label + " evaluation exited with code " + str(result.returncode))
    manifest = json.loads((case / "manifest.json").read_text())
    manifest["scores"] = scores
    if score_failures:
        manifest["status"] = "incomplete"
        manifest.setdefault("incomplete_reasons", []).extend(score_failures)
    write_json(case / "manifest.json", manifest)
    print("CASE_FINISHED", sequence, manifest["status"], str(case), flush=True)


def main():
    global AERIALVL_ROOT, ZHOUZHI_ROOT, PYTHON_VPR, TENSORRT_LIB
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sequence", choices=SEQUENCES, action="append",
                        help="Run only selected sequence(s); default is all remaining sequences")
    parser.add_argument("--archive-root", type=Path, default=ARCHIVE_DEFAULT)
    parser.add_argument("--aerialvl-root", type=Path, default=AERIALVL_ROOT,
                        help="Directory containing TD_XX bags and GT folders")
    parser.add_argument("--zhouzhi-root", type=Path, default=ZHOUZHI_ROOT)
    parser.add_argument("--python-executable", type=Path, default=PYTHON_VPR)
    parser.add_argument("--tensorrt-library-dir", type=Path, default=TENSORRT_LIB)
    parser.add_argument("--port", type=int, default=11431,
                        help="Private ROS master port; one sequence is run at a time")
    parser.add_argument("--min-free-gb", type=float, default=10.0)
    parser.add_argument("--run", action="store_true", help="Execute full 1x live runs; otherwise only preflight")
    parser.add_argument("--clock-mode", choices=("prime", "drain"))
    parser.add_argument("--clock-stamp", type=float)
    parser.add_argument("--record", type=Path, metavar="CASE")
    args = parser.parse_args()
    if args.clock_mode:
        if args.clock_stamp is None:
            parser.error("--clock-mode requires --clock-stamp")
        run_clock(args.clock_mode, args.clock_stamp)
        return
    if args.record:
        import yaml
        bag = yaml.safe_load((args.record / "bag_metadata.json").read_text())
        collect_telemetry(args.record, None, bag)
        return
    AERIALVL_ROOT = args.aerialvl_root.expanduser().resolve()
    ZHOUZHI_ROOT = args.zhouzhi_root.expanduser().resolve()
    PYTHON_VPR = args.python_executable.expanduser().resolve()
    TENSORRT_LIB = args.tensorrt_library_dir.expanduser().resolve()
    if not (1 <= args.port <= 65535):
        parser.error("--port must be between 1 and 65535")
    archive_root = args.archive_root.expanduser().resolve()
    selected = args.sequence or list(SEQUENCES)
    if len(set(selected)) != len(selected):
        parser.error("each --sequence may be given only once")
    if not archive_root.parent.is_dir():
        parser.error("archive parent directory does not exist: " + str(archive_root.parent))
    archive_root.mkdir(parents=True, exist_ok=True) if args.run else None
    env = ros_environment()
    plans = []
    for sequence in selected:
        info = sequence_info(sequence)
        plan = preflight(sequence, info, archive_root, env, int(args.min_free_gb * 1024**3))
        plans.append((plan, info))
        print(json.dumps(plan, ensure_ascii=False, indent=2), flush=True)
    if not args.run:
        print("Preflight only. Add --run to start the full original-bag 1x tests.", flush=True)
        return
    failures = []
    for plan, info in plans:
        free_bytes = shutil.disk_usage(archive_root).free
        required_bytes = int(args.min_free_gb * 1024**3)
        if free_bytes < required_bytes:
            raise RuntimeError(
                "Stopping before %s: free disk space is %.1f GiB; need %.1f GiB" % (
                    plan["sequence"], free_bytes / 1024**3, args.min_free_gb
                )
            )
        print("STARTING", plan["sequence"],
              "free_disk_gib=%.1f" % (free_bytes / 1024**3), flush=True)
        try:
            execute_case(args, plan, info, env)
        except Exception as exc:
            failures.append((plan["sequence"], repr(exc)))
            print("CASE_FAILED", plan["sequence"], repr(exc), flush=True)
    if failures:
        print("BATCH_FAILED", json.dumps(failures, ensure_ascii=False), flush=True)
        raise SystemExit(1)


if __name__ == "__main__":
    main()
