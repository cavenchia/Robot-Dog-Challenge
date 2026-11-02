# Headless build/test image: ROS 2 Humble + the stand-in nav2_msgs and the real transfer_interfaces.
FROM ros:humble-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends python3-pytest python3-numpy python3-yaml \
    && rm -rf /var/lib/apt/lists/*
