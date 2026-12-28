#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RVIZ_CFG="${SCRIPT_DIR}/ros2_ws/src/arduino_sensor_bridge/rviz/sensor_view.rviz"

# Allow local Docker containers to open GUI windows on X11/XWayland
xhost +local:docker >/dev/null 2>&1 || true

docker run --rm -it \
  --net=host \
  -e DISPLAY="${DISPLAY:-:0}" \
  -e QT_X11_NO_MITSHM=1 \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "${RVIZ_CFG}:/sensor_view.rviz:ro" \
  osrf/ros:humble-desktop \
  rviz2 -d /sensor_view.rviz
