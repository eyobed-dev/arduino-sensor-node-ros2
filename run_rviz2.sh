#!/usr/bin/env bash
# File:    run_rviz2.sh
# Project: Arduino Sensor Node for ROS 2 (ROBa, FIT BUT)
# Authors: Eyobed Awel Nuri, Adar Otineo, Kapembwa Mupundu
# Brief:   Enables local X11 access for Docker, then launches RViz2 inside a
#          ROS 2 Humble container pinned to the Ethernet interface.

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RVIZ_CFG="${SCRIPT_DIR}/ros2_ws/src/arduino_sensor_bridge/rviz/sensor_view.rviz"
DDS_CFG="${SCRIPT_DIR}/fastdds_eth.xml"

# Grant local Docker containers access to the X11/XWayland display before launch.
xhost +local:docker >/dev/null 2>&1 || true

# Pass through /dev/dri when available so RViz2 uses hardware OpenGL.
DRI_ARGS=()
if [ -d /dev/dri ]; then
  DRI_ARGS=(--device=/dev/dri:/dev/dri)
fi

docker run --rm -it \
  --net=host \
  "${DRI_ARGS[@]}" \
  -e DISPLAY="${DISPLAY:-:0}" \
  -e QT_X11_NO_MITSHM=1 \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/fastdds_eth.xml \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "${RVIZ_CFG}:/sensor_view.rviz:ro" \
  -v "${DDS_CFG}:/fastdds_eth.xml:ro" \
  osrf/ros:humble-desktop \
  rviz2 -d /sensor_view.rviz
