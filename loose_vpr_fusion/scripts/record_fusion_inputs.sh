#!/usr/bin/env bash
set -euo pipefail

if [[ $# -ne 2 ]]; then
    echo "Usage: ros2 run loose_vpr_fusion record_fusion_inputs.sh CASE_DIR FUSION_CONFIG" >&2
    exit 2
fi

case_dir="$(realpath -m "$1")"
source_config="$(realpath "$2")"
bag_path="${case_dir}/fusion_inputs"
config_snapshot="${case_dir}/fusion_config.yaml"
manifest_path="${case_dir}/input_manifest.json"

if [[ ! -f "${source_config}" ]]; then
    echo "Fusion config does not exist: ${source_config}" >&2
    exit 2
fi
if [[ -e "${bag_path}" || \
      -e "${config_snapshot}" || -e "${manifest_path}" ]]; then
    echo "Refusing to overwrite an existing Fusion replay case: ${case_dir}" >&2
    exit 2
fi

mkdir -p "${case_dir}"
cp -- "${source_config}" "${config_snapshot}"

source_root="${VINS_VPR_SOURCE_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"
if git -C "${source_root}" rev-parse HEAD > "${case_dir}/recording_source_commit.txt" 2>/dev/null; then
    :
elif git -C "${PWD}" rev-parse HEAD > "${case_dir}/recording_source_commit.txt" 2>/dev/null; then
    :
else
    echo "unknown" > "${case_dir}/recording_source_commit.txt"
fi

finalize_recording()
{
    local status=$?
    trap - EXIT INT TERM
    if [[ -d "${bag_path}" ]]; then
        echo "Validating and fingerprinting ${bag_path}"
        if ros2 run loose_vpr_fusion verify_fusion_input_bag.py \
            "${bag_path}" \
            --config "${config_snapshot}" \
            --write-manifest "${manifest_path}"; then
            if [[ ${status} -eq 130 ]]; then status=0; fi
        else
            status=2
        fi
    else
        echo "Recording did not produce ${bag_path}" >&2
        status=2
    fi
    exit "${status}"
}

trap finalize_recording EXIT
trap 'exit 130' INT TERM

echo "Recording the exact Fusion inputs into ROS 2 bag ${bag_path}"
echo "Stop with Ctrl-C after the dataset has finished."
ros2 bag record \
    --storage sqlite3 \
    --output "${bag_path}" \
    /vins_estimator/odometry \
    /loose_vpr/query \
    /loose_vpr/measurement
