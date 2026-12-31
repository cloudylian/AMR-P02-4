#!/usr/bin/env bash
# Kendalikan robot pakai keyboard (publish /cmd_vel)
exec "$(dirname "$0")/_ros.sh" "ros2 run teleop_twist_keyboard teleop_twist_keyboard"
