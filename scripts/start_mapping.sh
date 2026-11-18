#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
"${script_dir}/start_agent.sh"
source "${script_dir}/common.sh"

if [[ ! -f "${repo_root}/install/setup.bash" ]]; then
    echo "Repository is not built. Run: ${repo_root}/scripts/build.sh" >&2
    exit 1
fi

echo "Waiting up to 30 seconds for /scan..."
timeout 30 ros2 topic echo /scan --once >/dev/null
exec ros2 launch yahboomcar_nav mapping_all_launch.py
