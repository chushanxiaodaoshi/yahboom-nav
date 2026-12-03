#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${script_dir}/common.sh"

if [[ "$#" -ne 0 ]]; then
    echo "Usage: $0" >&2
    exit 2
fi

# Calibration owns the velocity and odometry pipelines for this run.
nodes="$(ros2 node list --no-daemon --spin-time 2)"
if grep -Eq '^/(controller_server|motion_guard|field_tracker|ekf_filter_node)$' <<< "$nodes"; then
    echo "先退出导航或建图，再运行标定。" >&2
    exit 1
fi

"${script_dir}/start_agent.sh"
run_dir="${repo_root}/bags/$(date +%Y%m%d_%H%M%S)_scan_calibration"
mkdir -p "${run_dir}"

ros2 launch yahboomcar_bringup yahboomcar_bringup_launch.py point_camera_down:=false >"${run_dir}/bringup.log" 2>&1 &
bringup_pid=$!
cleanup() {
    kill -INT "$bringup_pid" 2>/dev/null || true
    wait "$bringup_pid" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

echo "录包目录 ${run_dir}"
python3 "${script_dir}/record_scan_calibration.py" "${run_dir}/rosbag"
