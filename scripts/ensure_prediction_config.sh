#!/usr/bin/env bash
# Run before starting the Agent or publishing anything. ROS 2 Python data_files
# can be installed as copies even when colcon uses --symlink-install.
set -eo pipefail
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$repo_root"

config_current() {
    local share file
    share="$(ros2 pkg prefix --share yahboomcar_nav)" || return 1
    for file in launch/navigation_{all,dwb}_launch.py \
            params/{dwb_nav_params.yaml,navigate_fast.xml} rviz/view.rviz; do
        cmp -s "src/yahboomcar_nav/$file" "$share/$file" || return 1
    done
}

# Rebuild the plugin separately when its sources are newer than the .so.
plugin="$repo_root/install/yahboom_path_controller/lib/libcrossing_planner.so"
for file in src/yahboom_path_controller/src/{crossing_planner.cpp,detour.hpp}; do
    if [[ ! -f "$plugin" || "$file" -nt "$plugin" ]]; then
        colcon build --symlink-install --packages-select yahboom_path_controller
        break
    fi
done

if ! config_current; then
    echo 'Refreshing installed yahboomcar_nav launch files and parameters...'
    colcon build --symlink-install --packages-select yahboomcar_nav
    if ! config_current; then
        echo 'Installed navigation configuration still differs from this checkout. Check the ROS overlay.' >&2
        exit 1
    fi
fi
