# Gazebo Classic 11 on ROS 2 Humble for benchmark_lunar's lunar world (gzserver only, no GUI; Xvfb renders the GPU lidar).
FROM ros:humble-ros-base
RUN apt-get update -qq && DEBIAN_FRONTEND=noninteractive apt-get install -y -qq --no-install-recommends \
      ros-humble-gazebo-ros-pkgs ros-humble-xacro ros-humble-robot-state-publisher ros-humble-rmw-cyclonedds-cpp xvfb \
      python3-colcon-common-extensions && rm -rf /var/lib/apt/lists/*
