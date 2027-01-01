FROM ros:jazzy-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher ros-jazzy-joint-state-publisher-gui ros-jazzy-rviz2 liburdfdom-tools ros-jazzy-tf2-ros ros-jazzy-tf2-tools xvfb imagemagick x11-apps libgl1-mesa-dri && rm -rf /var/lib/apt/lists/*
# PHASE 03: Gazebo Harmonic
RUN apt-get update && apt-get install -y --no-install-recommends ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge && rm -rf /var/lib/apt/lists/*
# PHASE 04: ros2_control
RUN apt-get update && apt-get install -y --no-install-recommends ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-gz-ros2-control && rm -rf /var/lib/apt/lists/*
# PHASE 05: MoveIt 2 dan kandidat solver IK
RUN apt-get update && apt-get install -y --no-install-recommends ros-jazzy-moveit-ros-move-group ros-jazzy-moveit-planners-ompl ros-jazzy-moveit-kinematics ros-jazzy-moveit-simple-controller-manager ros-jazzy-moveit-ros-visualization ros-jazzy-moveit-configs-utils ros-jazzy-trac-ik-kinematics-plugin ros-jazzy-pick-ik && rm -rf /var/lib/apt/lists/*
