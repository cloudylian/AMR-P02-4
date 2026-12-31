#!/usr/bin/env bash
# Jalankan micro-ROS agent (jembatan ESP32 <-> ROS 2) lewat WiFi UDP port 8888
PORT="${1:-8888}"
echo "micro-ROS agent mendengarkan UDP port $PORT di IP:"
ip -4 -o addr show scope global | awk '{print "  " $2 ": " $4}'
exec docker run -it --rm --net=host --ipc=host --name microros_agent \
  microros/micro-ros-agent:jazzy udp4 --port "$PORT" -v4
