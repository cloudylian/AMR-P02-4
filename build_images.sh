#!/usr/bin/env bash
# Build image Docker: amr-ros (ROS 2 Jazzy + tools) dan amr-pio (PlatformIO)
set -e
cd "$(dirname "$0")/.."
docker build -t amr-ros -f docker/ros.Dockerfile docker
docker build -t amr-pio -f docker/pio.Dockerfile docker
