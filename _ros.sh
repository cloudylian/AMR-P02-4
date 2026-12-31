#!/usr/bin/env bash
# Skrip dasar: jalankan perintah ROS 2 di container amr-ros.
# Dipakai oleh skrip lain, contoh: ./scripts/_ros.sh "ros2 topic list"
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ARGS=(--rm --net=host --ipc=host -v "$ROOT":/amr -w /amr
      -u "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_LOG_DIR=/tmp/roslog)
[ -t 0 ] && ARGS+=(-it)
# LiDAR (USB serial)
for d in /dev/ttyUSB*; do
  [ -e "$d" ] && ARGS+=(--device "$d" --group-add "$(stat -c %g "$d")")
done
# Tampilan GUI (RViz)
if [ -n "$DISPLAY" ] && [ -d /tmp/.X11-unix ]; then
  ARGS+=(-e DISPLAY -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
  [ -n "$XAUTHORITY" ] && [ -f "$XAUTHORITY" ] && \
    ARGS+=(-e XAUTHORITY=/tmp/.Xauthority -v "$XAUTHORITY":/tmp/.Xauthority:ro)
  [ -e /dev/dri ] && ARGS+=(--device /dev/dri)
fi
exec docker run "${ARGS[@]}" amr-ros bash -c \
  "source /opt/ros/jazzy/setup.bash; [ -f /amr/ros_ws/install/setup.bash ] && source /amr/ros_ws/install/setup.bash; $*"
