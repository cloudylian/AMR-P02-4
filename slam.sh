#!/usr/bin/env bash
# Mode PEMETAAN: LiDAR + SLAM + rosbridge. Opsi: lidar_port:=/dev/ttyUSB0 lidar_baud:=115200
exec "$(dirname "$0")/_ros.sh" "ros2 launch amr_bringup slam.launch.py $*"
