FROM ros:jazzy-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher ros-jazzy-joint-state-publisher-gui ros-jazzy-rviz2 liburdfdom-tools ros-jazzy-tf2-ros ros-jazzy-tf2-tools xvfb imagemagick x11-apps libgl1-mesa-dri && rm -rf /var/lib/apt/lists/*
# PHASE 03: Gazebo Harmonic
RUN apt-get update && apt-get install -y --no-install-recommends ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge && rm -rf /var/lib/apt/lists/*
