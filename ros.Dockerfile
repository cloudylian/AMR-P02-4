# ROS 2 Jazzy + tool robot AMR: teleop, LiDAR, URDF, SLAM, Nav2, rosbridge (web), RViz
FROM ros:jazzy-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-teleop-twist-keyboard \
      ros-jazzy-rplidar-ros \
      ros-jazzy-robot-state-publisher \
      ros-jazzy-xacro \
      ros-jazzy-slam-toolbox \
      ros-jazzy-navigation2 \
      ros-jazzy-nav2-bringup \
      ros-jazzy-rosbridge-suite \
      ros-jazzy-rviz2 \
      python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*
RUN echo "source /opt/ros/jazzy/setup.bash" >> /etc/bash.bashrc \
 && echo "[ -f /amr/ros_ws/install/setup.bash ] && source /amr/ros_ws/install/setup.bash" >> /etc/bash.bashrc
