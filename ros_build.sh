#!/usr/bin/env bash
# Build paket ROS di ros_ws (jalankan ulang setelah mengubah launch/URDF/config)
exec "$(dirname "$0")/_ros.sh" "cd /amr/ros_ws && colcon build --symlink-install"
