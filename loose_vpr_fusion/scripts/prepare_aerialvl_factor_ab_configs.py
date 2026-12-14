#!/usr/bin/env python3
"""Generate explicit same-tile factor A/B configs from the current TD03 setup."""

import argparse
import re
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "config/scripts"))
import prepare_outputs as profiles
DATASET_ROOT = Path.home() / "Dataset/geoVINS/rosbag"


def calibration_values(dataset_dir):
    camera_file = dataset_dir / "kalibr_imucam_chain.yaml"
    imu_file = dataset_dir / "kalibr_imu_chain.yaml"
    camera = camera_file.read_text(encoding="utf-8")
    imu = imu_file.read_text(encoding="utf-8")

    block = re.search(r"T_cam_imu:.*?\n(?P<rows>(?:\s+- \[[^\n]+\]\n){4})",
                      camera, flags=re.S)
    if not block:
        raise RuntimeError("cannot parse T_cam_imu in {}".format(camera_file))
    matrix_rows = []
    for line in block.group("rows").splitlines()[:3]:
        matrix_rows.append([float(value.strip())
                            for value in line.split("[", 1)[1].split("]", 1)[0].split(",")])
    if any(len(row) != 4 for row in matrix_rows):
        raise RuntimeError("T_cam_imu must contain four values per row")

    def list_field(name):
        match = re.search(r"^\s*{}:\s*\[([^\]]+)\]".format(name), camera,
                          flags=re.M)
        if not match:
            raise RuntimeError("cannot parse {} in {}".format(name, camera_file))
        return [float(value.strip()) for value in match.group(1).split(",")]

    offset = re.search(r"^\s*time_offset:\s*([-+0-9.eE]+)", imu,
                       flags=re.M)
    if not offset:
        raise RuntimeError("cannot parse time_offset in {}".format(imu_file))
    return {
        "rotation": [matrix_rows[row][column]
                     for row in range(3) for column in range(3)],
        "translation": [matrix_rows[row][3] for row in range(3)],
        "distortion": list_field("distortion_coeffs"),
        "intrinsics": list_field("intrinsics"),
        "resolution": [int(value) for value in list_field("resolution")],
        "td": float(offset.group(1)),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("datasets", nargs="*", default=None)
    args = parser.parse_args()
    datasets = args.datasets or ["TD_07", "TD_10"]
    invalid = sorted(set(datasets) - {"TD_07", "TD_10"})
    if invalid:
        parser.error("unsupported dataset(s): {}".format(", ".join(invalid)))

    for dataset in datasets:
        dataset_dir = DATASET_ROOT / dataset
        output_dir = ROOT / "output/geovins" / dataset
        calibration = calibration_values(dataset_dir)
        truth_path = dataset_dir / (dataset + "_ecef_tum.txt")
        params, sources = profiles.resolve("aerialvl", "TD03", output_dir)
        vins = params["vins"]
        if dataset == "TD_10":
            vins["initialization_mode"] = "legacy"
        vins["image_width"], vins["image_height"] = calibration["resolution"]
        vins["td"] = calibration["td"]
        vins["extrinsicRotation"]["data"] = calibration["rotation"]
        vins["extrinsicTranslation"]["data"] = calibration["translation"]
        vins["distortion_parameters"] = dict(zip(("k1", "k2", "p1", "p2"), calibration["distortion"]))
        vins["projection_parameters"] = dict(zip(("fx", "fy", "cx", "cy"), calibration["intrinsics"]))
        params["fusion"]["gt_file_path"] = str(truth_path)
        params["fusion"]["same_tile_factor_covariance_inflation"] = 2.0
        for name in ("kalibr_imucam_chain.yaml", "kalibr_imu_chain.yaml"):
            sources[str(dataset_dir / name)] = profiles.digest((dataset_dir / name).read_bytes())
        runtime_dir = profiles.snapshot("aerialvl", dataset, output_dir, params, sources)
        for factor in (1, 2):
            params["fusion"]["same_tile_factor_covariance_inflation"] = float(factor)
            target = runtime_dir / ("fusion_config_factor%d.yaml" % factor)
            target.write_text(profiles.render(params)["fusion_config.yaml"], encoding="utf-8")
        print("{}: runtime configs -> {}".format(dataset, runtime_dir))
        print("  calibration td={:.6f}s, fx/fy/cx/cy={}".format(
            calibration["td"], calibration["intrinsics"]))
        print("  ECEF truth expected at {}".format(truth_path))


if __name__ == "__main__":
    main()
