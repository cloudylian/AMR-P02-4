#!/usr/bin/env bash
# Mode NAVIGASI: peta tersimpan + Nav2 + navigator rak + rosbridge (untuk web)
exec "$(dirname "$0")/_ros.sh" "ros2 launch amr_bringup nav.launch.py $*"
