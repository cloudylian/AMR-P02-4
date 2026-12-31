#!/usr/bin/env bash
# Buka RViz (lihat peta, LiDAR, posisi robot; set "2D Pose Estimate" & "Nav2 Goal")
exec "$(dirname "$0")/_ros.sh" "rviz2 -d /opt/ros/jazzy/share/nav2_bringup/rviz/nav2_default_view.rviz"
