#!/usr/bin/env python3
"""Generate explicit same-tile factor A/B configs from the current TD03 setup."""

import argparse
import re
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
TD03_RUNTIME = ROOT / "config/aerialvl/TD03"
TD03_FACTOR2 = TD03_RUNTIME / "fusion_config.yaml"
DATASET_ROOT = Path("/home/bds/Dataset/geoVINS/rosbag")


def replace_once(text, pattern, replacement, label, flags=0):
    result, count = re.subn(pattern, replacement, text, count=1, flags=flags)
    if count != 1:
        raise RuntimeError("could not update exactly one {} field".format(label))
    return result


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


def opencv_matrix(data, rows, cols):
    values = ", ".join("{:.12g}".format(value) for value in data)
    return "   rows: {}\n   cols: {}\n   dt: d\n   data: [{}]".format(
        rows, cols, values)


def update_vins_config(dataset, template, output_dir, calibration):
    text = replace_once(template, r'^output_path:.*$',
                        'output_path: "{}/vio"'.format(output_dir),
                        "output_path", flags=re.M)
    if dataset == "TD_10":
        text = replace_once(text, r'^initialization_mode:.*$',
                            'initialization_mode: "legacy"',
                            "initialization_mode", flags=re.M)
    text = replace_once(
        text,
        r"extrinsicRotation:\s*!!opencv-matrix\n.*?(?=\nextrinsicTranslation:)",
        "extrinsicRotation: !!opencv-matrix\n" +
        opencv_matrix(calibration["rotation"], 3, 3),
        "extrinsicRotation",
        flags=re.S,
    )
    text = replace_once(
        text,
        r"extrinsicTranslation:\s*!!opencv-matrix\n.*?(?=\n# Feature tracker)",
        "extrinsicTranslation: !!opencv-matrix\n" +
        opencv_matrix(calibration["translation"], 3, 1),
        "extrinsicTranslation",
        flags=re.S,
    )
    for field, values in (("distortion_parameters", calibration["distortion"]),
                          ("projection_parameters", calibration["intrinsics"])):
        names = ("k1", "k2", "p1", "p2") if field == "distortion_parameters" else ("fx", "fy", "cx", "cy")
        body = "\n".join("   {}: {:.12g}".format(name, value)
                         for name, value in zip(names, values))
        text = replace_once(text, r"{}:\n(?:\s+.*\n){{4}}".format(field),
                            field + ":\n" + body + "\n", field)
    width, height = calibration["resolution"]
    text = replace_once(text, r"image_width:\s*\d+", "image_width: {}".format(width), "image_width")
    text = replace_once(text, r"image_height:\s*\d+", "image_height: {}".format(height), "image_height")
    text = replace_once(text, r"^td:\s*[-+0-9.eE]+",
                        "td: {:.9g}".format(calibration["td"]), "td", flags=re.M)
    return text


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("datasets", nargs="*", default=None)
    args = parser.parse_args()
    datasets = args.datasets or ["TD_07", "TD_10"]
    invalid = sorted(set(datasets) - {"TD_07", "TD_10"})
    if invalid:
        parser.error("unsupported dataset(s): {}".format(", ".join(invalid)))

    vins_template = (TD03_RUNTIME / "vins_config.yaml").read_text(encoding="utf-8")
    fusion_template = TD03_FACTOR2.read_text(encoding="utf-8")
    query_template = (TD03_RUNTIME / "query_config.yaml").read_text(encoding="utf-8")
    matcher_template = (TD03_RUNTIME / "matcher_config.yaml").read_text(encoding="utf-8")
    vpr_template = (TD03_RUNTIME / "vpr_config.yaml").read_text(encoding="utf-8")

    for dataset in datasets:
        sequence = dataset.lower()
        dataset_dir = DATASET_ROOT / dataset
        output_dir = ROOT / "output/geovins" / dataset
        runtime_dir = output_dir / "runtime"
        runtime_dir.mkdir(parents=True, exist_ok=True)
        (output_dir / "vio").mkdir(parents=True, exist_ok=True)
        truth_path = dataset_dir / (dataset + "_ecef_tum.txt")
        calibration = calibration_values(dataset_dir)

        vins = update_vins_config(dataset, vins_template, output_dir, calibration)
        (runtime_dir / "vins_config.yaml").write_text(vins, encoding="utf-8")
        for source, target in ((query_template, "query_config.yaml"),
                               (matcher_template, "matcher_config.yaml"),
                               (vpr_template, "vpr_config.yaml")):
            content = source.replace("aerialvl/TD03/", "aerialvl/{}/".format(dataset.replace('_', '')))
            (runtime_dir / target).write_text(content, encoding="utf-8")

        fusion = fusion_template.replace(
            "/home/bds/Dataset/geoVINS/rosbag/TD_03/TD_03_ecef_tum.txt",
            str(truth_path))
        if fusion == fusion_template:
            raise RuntimeError("TD_03 GT path was not found in Fusion template")
        (runtime_dir / "fusion_config_factor2.yaml").write_text(fusion, encoding="utf-8")
        factor1 = replace_once(
            fusion,
            r"^same_tile_factor_covariance_inflation:\s*2\.0\s*$",
            "same_tile_factor_covariance_inflation: 1.0",
            "same_tile_factor_covariance_inflation",
            flags=re.M,
        )
        (runtime_dir / "fusion_config_factor1.yaml").write_text(factor1, encoding="utf-8")
        (runtime_dir / "fusion_config.yaml").write_text(fusion, encoding="utf-8")
        print("{}: runtime configs -> {}".format(dataset, runtime_dir))
        print("  calibration td={:.6f}s, fx/fy/cx/cy={}".format(
            calibration["td"], calibration["intrinsics"]))
        print("  ECEF truth expected at {}".format(truth_path))


if __name__ == "__main__":
    main()
