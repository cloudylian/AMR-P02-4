# PlatformIO untuk compile & flash firmware micro-ROS ESP32-S3
FROM python:3.12-slim
RUN apt-get update && apt-get install -y --no-install-recommends \
      git cmake build-essential \
    && rm -rf /var/lib/apt/lists/*
# Paket Python yang dibutuhkan micro_ros_platformio dipasang permanen di sini,
# supaya tidak diunduh & dipasang ulang setiap kali build (empy 3.3.4 harus terakhir).
RUN python -m venv /opt/venv \
    && /opt/venv/bin/pip install --no-cache-dir platformio \
         catkin-pkg lark-parser colcon-common-extensions importlib-resources \
         pyyaml pytz markupsafe==2.0.1 \
    && /opt/venv/bin/pip install --no-cache-dir empy==3.3.4 \
    && chmod -R a+rwX /opt/venv
ENV PATH=/opt/venv/bin:$PATH
WORKDIR /fw
