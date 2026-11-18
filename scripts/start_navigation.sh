#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
"${script_dir}/start_agent.sh"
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

echo "Waiting up to 30 seconds for /scan..."
timeout 30 ros2 topic echo /scan --once >/dev/null
echo "Navigation is starting with map: ${map_path}"
echo "In RViz, set 2D Pose Estimate once before setting any Nav2 Goal."
exec ros2 launch yahboomcar_nav navigation_all_launch.py maps:="${map_path}"
