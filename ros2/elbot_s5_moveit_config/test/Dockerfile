# Environment only. Build without any project files in the context.
FROM ros:jazzy-ros-base
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ros-jazzy-moveit ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-rviz2 xvfb \
    && rm -rf /var/lib/apt/lists/*
