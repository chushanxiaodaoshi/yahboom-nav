#!/usr/bin/env bash

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

source /opt/ros/humble/setup.bash

# Dependencies already installed on the current Yahboom VM.
for dependency_setup in \
    /home/yahboom/imu_ws/install/setup.bash \
    /home/yahboom/gmapping_ws/install/setup.bash \
    /home/yahboom/yahboomcar_ws/install/setup.bash
do
    if [[ -f "${dependency_setup}" ]]; then
        source "${dependency_setup}"
    fi
done

# Source this repository last so its packages override the factory workspace.
if [[ -f "${repo_root}/install/setup.bash" ]]; then
    source "${repo_root}/install/setup.bash"
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"
export ROS_LOCALHOST_ONLY=0
