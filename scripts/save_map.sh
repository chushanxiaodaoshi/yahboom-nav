#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${script_dir}/common.sh"

map_name="${1:-baseline_map}"
map_path="${repo_root}/maps/${map_name}"

ros2 run nav2_map_server map_saver_cli -f "${map_path}"
echo "Saved ${map_path}.pgm and ${map_path}.yaml"
