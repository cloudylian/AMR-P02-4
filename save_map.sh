#!/usr/bin/env bash
# Simpan peta hasil SLAM ke ros_ws/src/amr_bringup/maps/peta.{yaml,pgm}
exec "$(dirname "$0")/_ros.sh" \
  "ros2 run nav2_map_server map_saver_cli -f /amr/ros_ws/src/amr_bringup/maps/peta --ros-args -p save_map_timeout:=10.0"
