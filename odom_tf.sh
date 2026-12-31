#!/usr/bin/env bash
# Hanya node odom -> TF (sudah otomatis ikut di slam.sh / nav.sh)
exec "$(dirname "$0")/_ros.sh" "ros2 run amr_bringup odom_tf"
