#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "${script_dir}/common.sh"

if [[ "$#" -ne 2 ]]; then
    echo "Usage: $0 RUN_LABEL /absolute/path/to/map.yaml" >&2
    exit 2
fi

label="$1"
map_path="$2"
timestamp="$(date +%Y%m%d_%H%M%S)"
run_dir="${repo_root}/bags/${timestamp}_${label}"

mkdir -p "${run_dir}"

topics=(
    /scan
    /crossing_tracks
    /scan_tracking_raw
    /scan_deskewed
    /odom_raw
    /odom
    /imu
    /battery
    /cmd_vel
    /tf
    /tf_static
    /map
    /map_updates
    /amcl_pose
    /particle_cloud
    /goal_pose
    /plan
    /local_plan
    /navigate_to_pose/_action/status
    /navigate_to_pose/_action/feedback
    /navigate_to_pose/_action/result
    /rosout
)

if [[ "${RECORD_COSTMAPS:-0}" == "1" ]]; then
    topics+=(
        /local_costmap/costmap
        /local_costmap/costmap_updates
        /global_costmap/costmap
        /global_costmap/costmap_updates
    )
fi

{
    echo "timestamp=${timestamp}"
    echo "label=${label}"
    echo "branch=$(git -C "${repo_root}" branch --show-current)"
    echo "commit=$(git -C "${repo_root}" rev-parse HEAD)"
    echo "dirty=$(git -C "${repo_root}" status --porcelain | wc -l)"
    echo "map=${map_path}"
    echo "ros_domain_id=${ROS_DOMAIN_ID}"
    echo "hostname=$(hostname)"
    echo "kernel=$(uname -srmo)"
    echo "record_costmaps=${RECORD_COSTMAPS:-0}"
} > "${run_dir}/run_metadata.txt"

git -C "${repo_root}" diff > "${run_dir}/uncommitted.patch"
ros2 node list > "${run_dir}/nodes.txt" 2>&1 || true
ros2 topic list -t > "${run_dir}/topics.txt" 2>&1 || true
cp "${repo_root}/src/yahboomcar_nav/params/dwb_nav_params.yaml" \
    "${run_dir}/navigation_params.yaml"

if [[ -f "${map_path}" ]]; then
    cp "${map_path}" "${run_dir}/map.yaml"
    map_image="$(awk '/^image:/ {print $2; exit}' "${map_path}")"
    if [[ -n "${map_image}" && "${map_image}" != /* ]]; then
        map_image="$(dirname "${map_path}")/${map_image}"
    fi
    if [[ -f "${map_image:-}" ]]; then
        cp "${map_image}" "${run_dir}/map_image.${map_image##*.}"
    fi
fi

cat > "${run_dir}/run_notes.md" <<'EOF'
# Navigation run notes

- 场地：
- 起点：
- 目标点：
- 是否到达：
- 是否碰撞或人工急停：
- 总耗时：
- 最小目测障碍距离：
- 重规划/恢复现象：
- 定位是否漂移：
- 路径是否振荡：
- 其他观察：
EOF

echo "Recording to: ${run_dir}/rosbag"
echo "Press Ctrl+C after the navigation test."
if [[ "${RECORD_COSTMAPS:-0}" != "1" ]]; then
    echo "Costmaps are omitted to save disk. Use RECORD_COSTMAPS=1 when needed."
fi

set +e
ros2 bag record --output "${run_dir}/rosbag" "${topics[@]}"
record_rc=$?
set -e

ros2 bag info "${run_dir}/rosbag" > "${run_dir}/bag_info.txt" 2>&1 || true
echo "Recording finished: ${run_dir}"
exit "${record_rc}"
