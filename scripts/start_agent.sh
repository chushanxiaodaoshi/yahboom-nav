#!/usr/bin/env bash
set -eo pipefail

agent_name=yahboom-microros-agent

if sudo ss -lun | grep -qE '[:.]8090[[:space:]]'; then
    echo "UDP port 8090 is already active; reusing the running Agent."
    exit 0
fi

if sudo docker ps -a --format '{{.Names}}' | grep -qx "${agent_name}"; then
    sudo docker rm -f "${agent_name}" >/dev/null
fi

sudo docker run -d --rm \
    --name "${agent_name}" \
    --privileged \
    --net=host \
    -v /dev:/dev \
    -v /dev/shm:/dev/shm \
    microros/micro-ros-agent:humble \
    udp4 --port 8090 -v4 >/dev/null

echo "micro-ROS Agent started on UDP port 8090."
