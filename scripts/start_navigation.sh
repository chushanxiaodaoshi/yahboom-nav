#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

stop_robot() {
    # The ESP32 keeps the last velocity command, so send several zero commands
    # after Nav2 exits. Multiple samples also allow DDS discovery to complete.
    echo "Stopping robot..."
    ros2 topic pub -r 20 --times 10 /cmd_vel geometry_msgs/msg/Twist '{}' \
        >/dev/null 2>&1 || true
}

source "${script_dir}/common.sh"

if [[ "$#" -ne 1 ]]; then
    echo "Usage: $0 /absolute/path/to/map.yaml" >&2
    exit 2
fi

map_path="$1"
if [[ ! -f "${map_path}" ]]; then
    echo "Map does not exist: ${map_path}" >&2
    exit 1
fi

if [[ ! -f "${repo_root}/install/setup.bash" ]]; then
    echo "Repository is not built. Run: ${repo_root}/scripts/build.sh" >&2
    exit 1
fi

if [[ "${DYNAMIC_PREDICTION:-false}" == true ]]; then
    "${script_dir}/ensure_prediction_config.sh"
fi

"${script_dir}/start_agent.sh"
trap stop_robot EXIT

echo "Waiting up to 30 seconds for /scan..."
timeout 30 ros2 topic echo /scan --once >/dev/null
echo "Navigation is starting with map: ${map_path}"
echo "Keep the car stationary for startup scan matching. If ambiguous, use RViz 2D Pose Estimate."
map_dir="$(mktemp -d)"
trap 'stop_robot; rm -f -- "${map_dir}/navigation.yaml" "${map_dir}/navigation.pgm"; rmdir -- "${map_dir}"' EXIT
python3 "${script_dir}/clean_map.py" "${map_path}" "${map_dir}/navigation.yaml"
ros2 launch yahboomcar_nav navigation_all_launch.py maps:="${map_dir}/navigation.yaml" \
    dynamic_prediction:="${DYNAMIC_PREDICTION:-false}" \
    legacy_scan_period:="${LEGACY_SCAN_PERIOD:-0.0}" \
    legacy_scan_end_index:="${LEGACY_SCAN_END_INDEX:-0}" \
    legacy_scan_end_delay:="${LEGACY_SCAN_END_DELAY:-0.0}"
