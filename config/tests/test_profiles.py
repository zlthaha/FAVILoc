"""Regression checks for resolution, OpenCV compatibility and snapshot safety."""

import json
import re
import shutil
from unittest.mock import patch
import subprocess
from pathlib import Path
import sys
import tempfile
import unittest

import cv2
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import prepare_outputs as profiles


class Profiles(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory(prefix="profile test ")
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)

    def test_all_sequence_profiles(self):
        for dataset, sequence in profiles.iter_profiles():
            with self.subTest(sequence=sequence):
                run = self.folder / sequence
                params, sources = profiles.resolve(dataset, sequence, run)
                for key in ("visualize_imu_forward", "visualize_camera_size"):
                    self.assertNotIn(key, params["vins"])
                for key in ("window_scale_optimization_enabled", "local_scale_jump_detection_enabled",
                            "tracking_scale_prior_override_min_log_pull", "adaptive_sim2_tracking_enabled"):
                    self.assertNotIn(key, params["fusion"])
                self.assertIs(params["fusion"]["routine_window_scale_optimization_enabled"], True)
                runtime = profiles.snapshot(dataset, sequence, run, params, sources)
                manifest = json.loads((runtime / "manifest.json").read_text())
                self.assertEqual(len(manifest["runtime_configuration_sha256"]), 5)
                for name, expected in manifest["runtime_configuration_sha256"].items():
                    self.assertEqual(profiles.digest((runtime / name).read_bytes()), expected)
                self.assertEqual(Path(params["query"]["vins_config_file"]), runtime / "vins_config.yaml")
                fs = cv2.FileStorage(params["query"]["vins_config_file"], cv2.FILE_STORAGE_READ)
                try:
                    self.assertTrue(fs.isOpened())
                    for key in ("extrinsicTranslation", "extrinsicRotation"):
                        self.assertEqual(fs.getNode(key).mat().flatten().tolist(), params["vins"][key]["data"])
                    self.assertEqual(fs.getNode("td").real(), params["vins"]["td"])
                finally:
                    fs.release()
                with self.assertRaises(FileExistsError):
                    profiles.snapshot(dataset, sequence, run, params, sources)

    def test_node_audit_requires_diagnostics_and_valid_window(self):
        for detailed, start, end, enabled in (
                (False, 1060.0, 1070.0, False),
                (True, 0.0, 1070.0, False),
                (True, 1070.0, 1060.0, False),
                (True, 1060.0, 1070.0, True)):
            with self.subTest(detailed=detailed, start=start, end=end):
                override = {"fusion": {
                    "pose_graph_optimization_audit_start_sec": start,
                    "pose_graph_optimization_audit_end_sec": end,
                }}
                params, _ = profiles.resolve("zhouzhi", "Zhouzhi01", self.folder,
                                             override=override, record_diagnostics=detailed)
                expected = str(self.folder / "optimization_audit.tsv") if enabled else ""
                self.assertEqual(params["fusion"]["pose_graph_optimization_audit_file"], expected)
                self.assertEqual(params["fusion"]["record_diagnostics"], detailed)

    def test_diagnostics_are_opt_in_and_leave_estimation_unchanged(self):
        for dataset, sequence in profiles.iter_profiles():
            with self.subTest(sequence=sequence):
                args = dataset, sequence, self.folder / sequence
                normal, _ = profiles.resolve(*args)
                debug, _ = profiles.resolve(*args, record_diagnostics=True)
                self.assertTrue(debug["fusion"]["record_diagnostics"])
                self.assertFalse(normal["fusion"]["record_diagnostics"])
                self.assertEqual(normal["fusion"]["diagnostics_file"],
                                 debug["fusion"]["diagnostics_file"])
                for module, params in normal.items():
                    self.assertEqual(params.keys(), debug[module].keys())
                    for key, value in params.items():
                        if module != "fusion" and key.endswith("diagnostics_file"):
                            self.assertEqual(value, "")
                        elif module == "fusion" and key.startswith((
                                "record_diagnostics", "pose_graph_optimization_audit_",
                                "local_pair_scale_", "pair_scale_diagnostic_")):
                            continue
                        else:
                            self.assertEqual(value, debug[module][key], (module, key))
                if sequence == "TD03":
                    self.assertFalse(debug["fusion"]["pair_scale_diagnostic_enabled"])
                self.assertEqual(debug["fusion"]["pose_graph_optimization_audit_file"], "")
                if sequence == "TD01":
                    self.assertEqual(debug["fusion"]["local_pair_scale_history_size"], 15)

    def test_all_node_inputs_are_explicit(self):
        """Catch new node options missing from YAML and keys no node reads."""
        def source(path):
            return (profiles.ROOT.parent / path).read_text(encoding="utf-8")

        def ros_keys(code):
            return set(re.findall(
                r'(?:\.(?:param(?:<[^>]+>)?|getParam)\(\s*|'
                r'(?:optionalSize|requireString)Param\(nh_,\s*)"(\w+)"', code))

        vins = source("feature_tracker/src/parameters.cpp") + source("vins_estimator/src/parameters.cpp")
        camera = source("camera_model/src/camera_models/PinholeCamera.cc")
        # Compatibility checks before loadParameters reject retired modes; they are not knobs.
        fusion = source("loose_vpr_fusion/src/fusion_config.cpp").split("void loadParameters(")[1]
        fusion += source("loose_vpr_fusion/src/fusion_diagnostics.cpp")
        retrieval = source("loose_vpr_retrieval/src/vpr_loose_retrieval/config.py")
        expected = {
            "vins": set(re.findall(r'fsSettings\["(\w+)"\]', vins)) |
                    set(re.findall(r'fs\["(\w+)"\]', camera)),
            "query": ros_keys(source("loose_vpr_query/src/loose_vpr_query.cpp")),
            "vpr": set(re.findall(r'get_param\(\s*"~(\w+)"', retrieval)),
            "matcher": ros_keys(source("loose_vpr_matcher/src/loose_vpr_matcher.cpp")),
            "fusion": ros_keys(fusion),
        }
        for path in profiles.ROOT.glob("*/*/vins_config.yaml"):
            dataset, sequence = path.parent.parent.name, path.parent.name
            for detailed in (False, True):
                params, _ = profiles.resolve(dataset, sequence, self.folder,
                                             record_diagnostics=detailed)
                for module, names in expected.items():
                    with self.subTest(sequence=sequence, module=module, detailed=detailed):
                        self.assertEqual(names, set(params[module]))
                        self.assertNotIn(None, params[module].values())

    def test_sequences_are_self_contained(self):
        profiles_found = sorted(profiles.ROOT.glob("*/*/vins_config.yaml"))
        self.assertTrue(profiles_found)
        for path in profiles_found:
            dataset, sequence = path.parent.parent.name, path.parent.name
            with self.subTest(sequence=sequence):
                folder = self.folder / dataset / sequence
                folder.mkdir(parents=True)
                for module in profiles.MODULES:
                    name = module + "_config.yaml"
                    shutil.copyfile(path.parent / name, folder / name)
                for detailed in (False, True):
                    kw = dict(weights=self.folder / "weights", record_diagnostics=detailed)
                    before, _ = profiles.resolve(dataset, sequence, self.folder, **kw)
                    with patch.object(profiles, "ROOT", self.folder):
                        after, sources = profiles.resolve(dataset, sequence, self.folder, **kw)
                    for module, keys in (("vpr", ("database_manifest",)),
                                         ("matcher", ("satellite_cache_index", "satellite_metadata"))):
                        for key in keys:
                            after[module][key] = after[module][key].replace(str(self.folder.parent / "map_database"), str(profiles.ROOT.parent / "map_database"))
                    self.assertEqual(before, after)
                    yaml_sources = {name for name in sources if name.endswith(".yaml")}
                    self.assertEqual(yaml_sources, {str(f) for f in folder.iterdir()})

    def test_print_config_is_read_only(self):
        run = self.folder / "dry run"
        output = subprocess.check_output([
            sys.executable, profiles.__file__, "--dataset", "zhouzhi",
            "--sequence", "Zhouzhi01", "--run-dir", str(run), "--print-config",
        ])
        self.assertFalse(run.exists())
        settings = yaml.safe_load(output)
        expected, _ = profiles.resolve("zhouzhi", "Zhouzhi01", run)
        self.assertEqual(settings, expected)
        self.assertTrue(settings["query"]["yaw_prior_valid"])
        self.assertEqual(settings["vins"]["failure_detection_enabled"], 0)
        self.assertEqual(settings["fusion"]["recovery_min_baseline_m"], 40.0)
        self.assertFalse(settings["matcher"]["principal_extrapolation_gate_enabled"])

    def test_only_sensor_topics_are_configurable(self):
        params, _ = profiles.resolve("zhouzhi", "Zhouzhi01", self.folder)
        topics = {(module, k) for module, items in params.items()
                  for k in items if k.endswith("_topic")}
        self.assertEqual(topics, {("vins", "image_topic"), ("vins", "imu_topic"),
                                  ("vins", "gnss_topic"), ("query", "imu_orientation_topic")})
        self.assertNotIn("map_frame", params["fusion"])
        self.assertNotIn("vins_frame", params["fusion"])
        override = self.folder / "topics.yaml"
        override.write_text("query: {image_topic: /raw}")
        with self.assertRaisesRegex(ValueError, "remap"):
            profiles.resolve("zhouzhi", "Zhouzhi01", self.folder, override)
        override.write_text("vins: {image_topic: /raw}")
        changed, _ = profiles.resolve("zhouzhi", "Zhouzhi01", self.folder, override)
        self.assertEqual(changed["vins"]["image_topic"], "/raw")

    def test_stale_sequence_fields_fail_explicitly(self):
        src = profiles.ROOT / "zhouzhi/Zhouzhi01"
        dst = self.folder / "zhouzhi/Zhouzhi01"
        shutil.copytree(src, dst)
        with patch.object(profiles, "ROOT", self.folder):
            for key in ("query_topic", "database_id", "query_clahe_enabled"):
                path = dst / "matcher_config.yaml"
                path.write_text((src / path.name).read_text() + "\n" + key + ": stale\n")
                with self.assertRaisesRegex(ValueError, key):
                    profiles.resolve("zhouzhi", "Zhouzhi01", self.folder)

    def test_shared_preprocessing_and_generated_paths(self):
        override = self.folder / "experiment.yaml"
        override.write_text("vpr: {query_clahe_enabled: false}")
        weights = self.folder / "custom weights"
        params, _ = profiles.resolve("aerialvl", "TD03", self.folder, override,
                                     weights=weights, record_diagnostics=True)
        for module in ("matcher", "vpr"):
            self.assertFalse(params[module]["query_clahe_enabled"])
        self.assertEqual(Path(params["matcher"]["superpoint_onnx"]).parent, weights / "superpoint")
        self.assertEqual(Path(params["matcher"]["lightglue_engine"]).parent, weights / "lightglue")
        self.assertEqual(Path(params["vpr"]["dino_engine_file"]).parent, weights / "dino")
        self.assertEqual(Path(params["fusion"]["internal_result_file"]),
                         self.folder / "fusion_internal.txt")
        self.assertEqual(Path(params["matcher"]["raw_match_diagnostics_file"]),
                         self.folder / "matcher_match_points.tsv")
        override.write_text("matcher: {record_match_points: false}")
        no_points, _ = profiles.resolve("aerialvl", "TD03", self.folder, override,
                                        record_diagnostics=True)
        self.assertEqual(no_points["matcher"]["raw_match_diagnostics_file"], "")
        override.write_text("matcher: {query_clahe_enabled: false}")
        with self.assertRaisesRegex(ValueError, "matcher.query_clahe_enabled"):
            profiles.resolve("aerialvl", "TD03", self.folder, override)

    def test_order_and_omitted_parameters(self):
        before, _ = profiles.resolve("aerialvl", "TD03", self.folder)
        self.assertEqual(before["vins"]["freq"], 7)
        self.assertNotIn("local_scale_jump_min_witnesses", before["fusion"])
        override = self.folder / "experiment.yaml"
        override.write_text("vins: {freq: 9}\nquery: {yaw_prior_valid: false}\n")
        after, _ = profiles.resolve("aerialvl", "TD03", self.folder, override)
        self.assertEqual(after["vins"]["freq"], 9)
        self.assertIs(after["query"]["yaw_prior_valid"], False)
        self.assertEqual(before["fusion"], after["fusion"])

    def test_map_selection_and_mismatched_ids(self):
        bundle = self.folder / "runtime_paths.yaml"
        bundle.write_text(yaml.safe_dump(dict(database_id="map", database_manifest="a.json",
                                              satellite_cache_index="b.yaml", satellite_metadata="c.yaml")))
        manifest = self.folder / "a.json"
        manifest.write_text(json.dumps({"database_id": "map", "descriptor_format": "model-a"}))
        params, sources = profiles.resolve("zhouzhi", "Zhouzhi02", self.folder, map_file=self.folder)
        self.assertIn(str(manifest), sources)
        self.assertEqual(params["vpr"]["database_id"], "map")
        self.assertIn("model-a", params["vpr"]["vpr_config_id"])
        self.assertEqual(params["matcher"]["database_id"], "map")
        global_only, _ = profiles.resolve("zhouzhi", "Zhouzhi02", self.folder,
                                          override={"vpr": {"retrieval_policy": "global_always"}},
                                          map_file=bundle)
        self.assertEqual(global_only["vpr"]["vpr_config_id"], "map-model-a-global")
        self.assertEqual(params["vpr"]["database_manifest"], str(self.folder / "a.json"))
        override = self.folder / "experiment.yaml"
        manifest.write_text(json.dumps({"database_id": "different", "descriptor_format": "model-a"}))
        with self.assertRaisesRegex(ValueError, "database IDs"):
            profiles.resolve("zhouzhi", "Zhouzhi02", self.folder, map_file=bundle)
        override.write_text("matcher: {database_id: different}")
        with self.assertRaises(ValueError):
            profiles.resolve("zhouzhi", "Zhouzhi02", self.folder, override, bundle)

    def test_legacy_scale_override(self):
        override = self.folder / "legacy.yaml"
        override.write_text("fusion: {window_scale_optimization_enabled: false}")
        with self.assertRaisesRegex(ValueError, "per-node scale"):
            profiles.resolve("aerialvl", "TD01", self.folder, override)
        override.write_text("fusion: {window_scale_optimization_enabled: true, "
                            "routine_window_scale_optimization_enabled: false}")
        params, _ = profiles.resolve("aerialvl", "TD01", self.folder, override)
        self.assertNotIn("window_scale_optimization_enabled", params["fusion"])
        self.assertIs(params["fusion"]["routine_window_scale_optimization_enabled"], False)

    def test_no_invalid_profiles(self):
        with self.assertRaises(ValueError):
            profiles.resolve("..", "TD01", self.folder)
        self.assertIsInstance(yaml.safe_load(profiles.scalar(8.0e-5)), float)


if __name__ == "__main__":
    unittest.main()
