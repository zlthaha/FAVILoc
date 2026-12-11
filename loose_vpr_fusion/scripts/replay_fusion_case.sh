#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 2 || $# -gt 4 ]]; then
    echo "Usage: ros2 run loose_vpr_fusion replay_fusion_case.sh CASE_DIR RUN_NAME [RATE] [CONFIG_OVERRIDE]" >&2
    exit 2
fi

case_dir="$(realpath "$1")"
run_name="$2"
rate="${3:-1.0}"
config_override="${4:-}"
factor_sigma_override="${POSE_GRAPH_FACTOR_SIGMA_M:-}"
optimization_audit_enabled="${POSE_GRAPH_OPTIMIZATION_AUDIT:-0}"
optimization_audit_start_sec="${POSE_GRAPH_OPTIMIZATION_AUDIT_START_SEC:-0}"
optimization_audit_end_sec="${POSE_GRAPH_OPTIMIZATION_AUDIT_END_SEC:-0}"
if [[ ! "${run_name}" =~ ^[A-Za-z0-9._-]+$ ]]; then
    echo "RUN_NAME may contain only letters, digits, '.', '_' and '-'." >&2
    exit 2
fi
if ! [[ "${rate}" =~ ^[0-9]+([.][0-9]+)?$ ]] || \
   ! /usr/bin/python3 -c 'import sys; sys.exit(0 if float(sys.argv[1]) > 0.0 else 1)' "${rate}"; then
    echo "RATE must be a positive decimal number." >&2
    exit 2
fi
if [[ -n "${factor_sigma_override}" ]] &&
   { ! [[ "${factor_sigma_override}" =~ ^[0-9]+([.][0-9]+)?$ ]] ||
     ! /usr/bin/python3 -c 'import sys; sys.exit(0 if float(sys.argv[1]) >= 0.0 else 1)' "${factor_sigma_override}"; }; then
    echo "POSE_GRAPH_FACTOR_SIGMA_M must be a non-negative decimal." >&2
    exit 2
fi
if [[ "${optimization_audit_enabled}" != "0" &&
      "${optimization_audit_enabled}" != "1" ]]; then
    echo "POSE_GRAPH_OPTIMIZATION_AUDIT must be 0 or 1." >&2
    exit 2
fi
if [[ "${optimization_audit_enabled}" == "1" ]] &&
   { ! [[ "${optimization_audit_start_sec}" =~ ^[0-9]+([.][0-9]+)?$ ]] ||
     ! [[ "${optimization_audit_end_sec}" =~ ^[0-9]+([.][0-9]+)?$ ]] ||
     ! /usr/bin/python3 -c 'import sys; sys.exit(0 if float(sys.argv[2]) > float(sys.argv[1]) else 1)' \
         "${optimization_audit_start_sec}" "${optimization_audit_end_sec}"; }; then
    echo "Optimization audit requires valid START_SEC < END_SEC." >&2
    exit 2
fi

bag_path="${case_dir}/fusion_inputs"
config_path="${case_dir}/fusion_config.yaml"
run_config_path="${config_path}"
if [[ -n "${config_override}" ]]; then
    run_config_path="$(realpath "${config_override}")"
    if [[ ! -f "${run_config_path}" ]]; then
        echo "Fusion config override does not exist: ${run_config_path}" >&2
        exit 2
    fi
fi
input_manifest="${case_dir}/input_manifest.json"
run_dir="${case_dir}/runs/${run_name}"

if [[ ! -d "${bag_path}" ]]; then
    echo "Incomplete Fusion replay case; missing ROS 2 bag directory ${bag_path}" >&2
    exit 2
fi
for required_file in "${config_path}" "${input_manifest}"; do
    if [[ ! -f "${required_file}" ]]; then
        echo "Incomplete Fusion replay case; missing ${required_file}" >&2
        exit 2
    fi
done
if [[ -e "${run_dir}" ]]; then
    echo "Refusing to overwrite an existing replay run: ${run_dir}" >&2
    exit 2
fi

ros2 run loose_vpr_fusion verify_fusion_input_bag.py \
    "${bag_path}" \
    --config "${config_path}" \
    --check-manifest "${input_manifest}"

mkdir -p "${run_dir}"
echo "running" > "${run_dir}/RUNNING"
source_candidate="${VINS_VPR_SOURCE_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"
source_root="$(git -C "${source_candidate}" rev-parse --show-toplevel 2>/dev/null || \
    git -C "${PWD}" rev-parse --show-toplevel 2>/dev/null || true)"
source_commit="unknown"
source_dirty="unknown"
if [[ -n "${source_root}" ]]; then
    source_commit="$(git -C "${source_root}" rev-parse HEAD)"
    source_dirty="false"
    if ! git -C "${source_root}" diff --quiet --ignore-submodules -- 2>/dev/null || \
       ! git -C "${source_root}" diff --cached --quiet --ignore-submodules -- 2>/dev/null; then
        source_dirty="true"
    fi
fi
{
    printf 'fusion_source_commit=%s\n' "${source_commit}"
    printf 'fusion_tracked_worktree_dirty=%s\n' "${source_dirty}"
    printf 'input_manifest_sha256=%s\n' "$(sha256sum "${input_manifest}" | cut -d ' ' -f 1)"
    printf 'manifest_config_sha256=%s\n' "$(sha256sum "${config_path}" | cut -d ' ' -f 1)"
    printf 'config_sha256=%s\n' "$(sha256sum "${run_config_path}" | cut -d ' ' -f 1)"
    printf 'config_path=%s\n' "${run_config_path}"
    printf 'config_override=%s\n' "$([[ -n "${config_override}" ]] && echo true || echo false)"
    printf 'replay_rate=%s\n' "${rate}"
    printf 'pose_graph_factor_sigma_override_m=%s\n' "${factor_sigma_override:-none}"
    printf 'pose_graph_optimization_audit_enabled=%s\n' "${optimization_audit_enabled}"
    printf 'pose_graph_optimization_audit_window_sec=%s..%s\n' \
        "${optimization_audit_start_sec}" "${optimization_audit_end_sec}"
    printf 'started_utc=%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)"
} > "${run_dir}/run_metadata.txt"

echo "Replaying fixed Fusion inputs into ${run_dir}"
set +e
ros2 launch loose_vpr_fusion replay_fusion_inputs.launch.py \
    bag:="${bag_path}" \
    config:="${run_config_path}" \
    output_dir:="${run_dir}" \
    rate:="${rate}" \
    pose_graph_factor_sigma_m:="${factor_sigma_override:--1.0}" \
    pose_graph_optimization_audit_enabled:="${optimization_audit_enabled}" \
    pose_graph_optimization_audit_start_sec:="${optimization_audit_start_sec}" \
    pose_graph_optimization_audit_end_sec:="${optimization_audit_end_sec}"
launch_status=$?
set -e

if [[ ${launch_status} -ne 0 ]]; then
    echo "Fusion replay failed with status ${launch_status}" >&2
    exit "${launch_status}"
fi

outputs=(
    "${run_dir}/fusion_public.txt"
    "${run_dir}/fusion_internal.txt"
    "${run_dir}/fusion_diagnostics.tsv"
)
for output in "${outputs[@]}"; do
    if [[ ! -s "${output}" ]]; then
        echo "Fusion replay did not produce a non-empty output: ${output}" >&2
        exit 2
    fi
    if ! awk 'NF && $1 !~ /^#/ { found = 1 } END { exit(found ? 0 : 1) }' "${output}"; then
        echo "Fusion replay output contains no data row: ${output}" >&2
        exit 2
    fi
done
audit_output="${run_dir}/pose_graph_optimization_audit.tsv"
if [[ "${optimization_audit_enabled}" == "1" ]]; then
    if [[ ! -s "${audit_output}" ]]; then
        echo "Fusion replay did not produce the requested optimization audit: ${audit_output}" >&2
        exit 2
    fi
    outputs+=("${audit_output}")
fi
sha256sum "${outputs[@]}" > "${run_dir}/output_sha256.txt"
printf 'completed_utc=%s\n' "$(date -u +%Y-%m-%dT%H:%M:%SZ)" >> "${run_dir}/run_metadata.txt"
mv "${run_dir}/RUNNING" "${run_dir}/COMPLETE"

echo "Fusion replay complete: ${run_dir}"
echo "Output fingerprints: ${run_dir}/output_sha256.txt"
