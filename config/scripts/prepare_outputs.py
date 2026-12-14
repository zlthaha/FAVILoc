#!/usr/bin/env python3
"""Resolve a FAVILoc profile into the five original ROS/OpenCV inputs."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import sys
from datetime import datetime

import yaml


ROOT = Path(__file__).resolve().parents[1]
if not (ROOT / "package.xml").is_file():
    from ament_index_python.packages import get_package_share_directory
    ROOT = Path(get_package_share_directory("vins_vpr_config")).resolve()
PROJECT = Path(os.getenv("FAVILOC_ROOT", ROOT.parent)).expanduser().resolve()
MODULES = ("vins", "query", "vpr", "matcher", "fusion")
SENSOR_TOPICS = {("vins", "image_topic"), ("vins", "imu_topic"), ("vins", "gnss_topic"),
                 ("query", "imu_orientation_topic")}


def iter_profiles():
    """Yield the dataset and sequence names shipped with the package."""
    for dataset in ("aerialvl", "zhouzhi"):
        for path in sorted((ROOT / dataset).iterdir()):
            if path.is_dir() and not path.name.startswith("."):
                yield dataset, path.name


def digest(data):
    return hashlib.sha256(data).hexdigest()


def apply_override(settings, changes):
    """Allow only parameters owned by the active sequence."""
    for module, params in changes.items():
        if module not in settings or not isinstance(params, dict):
            raise ValueError("Expected a module mapping: " + module)
        for key, value in params.items():
            if module == "fusion" and key == "window_scale_optimization_enabled":
                if value is not True:
                    raise ValueError("Fusion requires per-node scale optimization")
                continue
            if key not in settings[module]:
                raise ValueError(f"Unknown or fixed setting {module}.{key}; use ROS remap for topics")
            if value is None:
                raise ValueError(f"Specify a value for {module}.{key}")
            settings[module][key] = value


def bind_paths(settings, run, weights, detailed):
    """Generate node inputs for this run. No model/output path is a tuning knob."""
    run = Path(run).expanduser().resolve()
    weights = Path(weights).expanduser().resolve() if weights else PROJECT / "weights"
    for params in settings.values():
        for key, value in params.items():
            if isinstance(value, str):
                params[key] = (value.replace("{weights}", str(weights))
                               .replace("{map_database}", str(PROJECT / "map_database"))
                               .replace("{runtime}", str(run / "runtime"))
                               .replace("{run}", str(run)))

    def log(name, enabled):
        return str(run / name) if enabled else ""

    settings["vins"]["output_path"] = str(run / "vio")
    settings["query"].update(
        vins_config_file=str(run / "runtime/vins_config.yaml"),
        preprocessing_diagnostics_file=log("query_preprocessing.tsv", detailed))
    settings["vpr"].update(
        dino_engine_file=str(weights / "dino/dino_key9_s4_fp32.engine"),
        diagnostics_file=log("retrieval_candidates.tsv", detailed))
    matcher = settings["matcher"]
    for model, stem in (("superpoint", "superpoint_v1_sim_int32"),
                        ("lightglue", "superpoint_lightglue")):
        for ext in ("onnx", "engine"):
            matcher[model + "_" + ext] = str(weights / model / (stem + "." + ext))
    save_points = matcher.pop("record_match_points")
    matcher.update(
        candidate_diagnostics_file=log("matcher_candidates.tsv", detailed),
        raw_match_diagnostics_file=log("matcher_match_points.tsv", detailed and save_points))
    fusion = settings["fusion"]
    start = fusion["pose_graph_optimization_audit_start_sec"]
    end = fusion["pose_graph_optimization_audit_end_sec"]
    fusion.update(
        fused_result_file=str(run / "fusion_public.txt"),
        internal_result_file=str(run / "fusion_internal.txt"),
        diagnostics_file=str(run / "fusion_diagnostics.tsv"),
        record_diagnostics=detailed,
        pose_graph_optimization_audit_file=log("optimization_audit.tsv", detailed and 0 < start < end))


def bind_database(settings, expected_id, sources):
    """Use the retrieval manifest as the authority for the two online nodes."""
    vpr, matcher = settings["vpr"], settings["matcher"]
    manifest = Path(vpr["database_manifest"])
    matcher["query_clahe_enabled"] = vpr["query_clahe_enabled"]
    if manifest.is_file():
        raw = manifest.read_bytes()
        sources[str(manifest)] = digest(raw)
        meta = json.loads(raw)
        database_id = meta.get("database_id")
        descriptor = meta.get("descriptor_format")
        if not isinstance(database_id, str) or not database_id.strip():
            raise ValueError("Missing database_id in " + str(manifest))
        if expected_id and database_id != expected_id:
            raise ValueError("Map bundle and manifest database IDs must agree")
        if not isinstance(descriptor, str) or not descriptor.strip():
            raise ValueError("Missing descriptor_format in " + str(manifest))
        policy = "position" if vpr["fused_position_prediction_enabled"] else "global"
        vpr["vpr_config_id"] = f"{database_id}-{descriptor}-{policy}"
    else:
        # A source checkout can preview settings or run VIO before map preprocessing.
        # Retrieval still requires an actual manifest and rejects missing assets.
        database_id = expected_id or ""
        vpr["vpr_config_id"] = ""
    vpr["database_id"] = matcher["database_id"] = database_id


def resolve(dataset, sequence, run, override=None, map_file=None, weights=None,
            *, record_diagnostics=False):
    for name in (dataset, sequence):
        if not re.fullmatch(r"[A-Za-z0-9_-]+", name):
            raise ValueError("Invalid profile name: " + name)
    sources = {}

    def read(path):
        raw = path.read_bytes()
        sources[str(path)] = digest(raw)
        values = yaml.safe_load(raw)
        if not isinstance(values, dict):
            raise ValueError("Expected a mapping in " + str(path))
        return values

    folder = ROOT / dataset / sequence
    settings = {}
    for module in MODULES:
        path = folder / (module + "_config.yaml")
        params = read(path)
        for key in params:
            if key.endswith("_topic") and (module, key) not in SENSOR_TOPICS:
                raise ValueError(f"Fixed topic {module}.{key}; use ROS remap")
            if key in ("map_frame", "vins_frame", "database_id", "vpr_config_id") or (
                    module == "matcher" and key == "query_clahe_enabled"):
                raise ValueError(f"Remove fixed or derived setting {module}.{key} from {path}")
        detailed = params.pop("diagnostics_overrides", {})
        if not isinstance(detailed, dict) or not detailed.keys() <= params.keys():
            raise ValueError("Invalid diagnostics_overrides in " + str(path))
        if record_diagnostics:
            params.update(detailed)
        settings[module] = params

    # A map supplied on the command line replaces both halves of the map bundle.
    expected_id = None
    if map_file:
        path = Path(map_file).expanduser()
        if path.is_dir():
            path = path / "runtime_paths.yaml"
        path = path.resolve()
        paths = read(path)
        expected_id = paths["database_id"]
        if not expected_id:
            raise ValueError("Map bundle has an empty database_id")
        for module, keys in (("vpr", ("database_manifest",)),
                             ("matcher", ("satellite_cache_index", "satellite_metadata"))):
            for key in keys:
                ref = paths[key]
                if not ref:
                    raise ValueError("Empty map asset: " + key)
                settings[module][key] = ref if ref.startswith("{weights}/") else str(path.parent / ref)
    if override:
        changes = override if isinstance(override, dict) else read(Path(override).expanduser().resolve())
        apply_override(settings, changes)
    bind_paths(settings, run, weights, record_diagnostics)
    bind_database(settings, expected_id, sources)
    return settings, sources


def scalar(value):
    # YAML 1.1 interprets "8e-05" as a string; FileStorage treats it as real.
    text = json.dumps(value, ensure_ascii=False, allow_nan=False)
    if isinstance(value, float) and "e" in text and "." not in text:
        return text.replace("e", ".0e")
    return text


def opencv_yaml(params):
    # FileStorage needs its own header, double-quoted strings and matrix tags.
    lines = ["%YAML:1.0", ""]
    for key, value in params.items():
        if isinstance(value, dict):
            tag = " !!opencv-matrix" if "data" in value else ""
            lines.append(key + ":" + tag)
            for field, item in value.items():
                lines.append("   " + field + ": " + scalar(item))
        else:
            lines.append(key + ": " + scalar(value))
    return "\n".join(lines) + "\n"


def render(settings):
    return {m + "_config.yaml": (opencv_yaml(p) if m == "vins" else
            yaml.safe_dump(p, sort_keys=False, allow_unicode=True))
            for m, p in settings.items()}


def snapshot(dataset, sequence, run, settings, sources):
    run = Path(run).expanduser().resolve()
    runtime = run / "runtime"
    files = render(settings)
    runtime.mkdir(parents=True, exist_ok=False)
    for name, content in files.items():
        (runtime / name).write_text(content, encoding="utf-8")
    for params in settings.values():
        for key, value in params.items():
            if not value:
                continue
            if key == "output_path":
                Path(value).mkdir(parents=True, exist_ok=True)
            elif key.endswith(("_result_file", "_audit_file", "diagnostics_file")):
                Path(value).parent.mkdir(parents=True, exist_ok=True)
    manifest = {
        "dataset": dataset, "sequence": sequence, "generated_at": datetime.now().astimezone().isoformat(),
        "source_sha256": sources,
        "runtime_configuration_sha256": {k: digest(v.encode("utf-8")) for k, v in files.items()},
    }
    (runtime / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    return runtime


def module_input(filename):
    """Resolve an installed sequence file once; accept ready runtime inputs unchanged."""
    path = Path(filename).expanduser().resolve()
    if path.name not in {module + "_config.yaml" for module in MODULES}:
        return str(path)
    dataset, sequence = path.parent.parent.name, path.parent.name
    if (ROOT / dataset / sequence / path.name).resolve() != path:
        return str(path)
    return str(launch_snapshot(dataset, sequence) / path.name)


def launch_snapshot(dataset, sequence, run_dir="", map_file="", weights="", override="",
                    record_diagnostics=False):
    run = (Path(run_dir).expanduser().resolve() if run_dir else
           PROJECT / "output" / dataset / sequence /
           datetime.now().strftime("run_%Y%m%d_%H%M%S_%f"))
    settings, sources = resolve(dataset, sequence, run, override, map_file, weights,
                                record_diagnostics=record_diagnostics)
    if run.exists() and any(run.iterdir()):
        raise ValueError("Use a new, empty run directory: " + str(run))
    return snapshot(dataset, sequence, run, settings, sources)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", required=True)
    parser.add_argument("--sequence", required=True)
    parser.add_argument("--run-dir", type=Path)
    parser.add_argument("--record-diagnostics", action="store_true")
    parser.add_argument("--print-config", action="store_true",
                        help="Print all resolved module settings as YAML without creating a run")
    parser.add_argument("--override", help="Final module overrides YAML")
    parser.add_argument("--map", help="Map bundle directory or runtime_paths.yaml")
    parser.add_argument("--weights", help="Directory containing dino, lightglue and superpoint")
    args = parser.parse_args()
    run = args.run_dir or (PROJECT / "output" / args.dataset / args.sequence /
                           datetime.now().strftime("run_%Y%m%d_%H%M%S_%f"))
    settings, sources = resolve(args.dataset, args.sequence, run, args.override, args.map, args.weights,
                                record_diagnostics=args.record_diagnostics)
    if args.print_config:
        print(yaml.safe_dump(settings, sort_keys=False, allow_unicode=True), end="")
        return
    if run.expanduser().exists() and any(run.expanduser().iterdir()):
        parser.error("Use a new, empty run directory: " + str(run))
    runtime = snapshot(args.dataset, args.sequence, run, settings, sources)
    print("FAVILoc configuration: " + str(runtime), file=sys.stderr)
    print(runtime, end="\n" if sys.stdout.isatty() else "")


if __name__ == "__main__":
    main()
