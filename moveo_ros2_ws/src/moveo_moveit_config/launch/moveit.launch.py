"""Gazebo + MoveIt 2 + RViz: ros2 launch moveo_moveit_config moveit.launch.py [gui:=false] [rviz:=false] [ik:=plugin]
[obstacle:=true] [world:=file.sdf]"""
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SHARE = Path(get_package_share_directory("moveo_moveit_config"))
DESCRIPTION = Path(get_package_share_directory("moveo_description"))
GAZEBO = Path(get_package_share_directory("moveo_gazebo"))


def load(path):
    return yaml.safe_load(path.read_text())


def joint_limits():
    """Batas MoveIt dari joints.yaml, sedikit di dalam batas controller (moveo_control.xacro)."""
    limits = {}
    for name, j in load(DESCRIPTION / "config/joints.yaml").items():
        if "upper" in j:
            limits[name] = {
                "has_position_limits": True, "min_position": j["lower"] + 0.02, "max_position": j["upper"] - 0.02,
                "has_velocity_limits": True, "max_velocity": 0.9 * j["velocity"],
                "has_acceleration_limits": True, "max_acceleration": j.get("acceleration", 10.0)}
    limits["gripper_joint"]["min_position"] = -0.01
    # Jarak aman 5 mm terhadap benda luar. Untuk papan dasar dinolkan di load_scene.py
    return {"default_robot_padding": 0.005,
            "default_velocity_scaling_factor": 0.5, "default_acceleration_scaling_factor": 0.5, "joint_limits": limits}


def nodes(context):
    kinematics = load(SHARE / "config/kinematics.yaml")
    if ik := LaunchConfiguration("ik").perform(context):
        kinematics["arm"]["kinematics_solver"] = ik
    model = {
        "robot_description": ParameterValue(
            Command(["xacro ", str(DESCRIPTION / "urdf/moveo.urdf.xacro"), " j4_geared:=", LaunchConfiguration("j4_geared")]),
            value_type=str),
        "robot_description_semantic": (SHARE / "config/moveo.srdf").read_text(),
        "robot_description_kinematics": kinematics,
        "robot_description_planning": joint_limits(),
        "use_sim_time": True}
    world, obstacle = [LaunchConfiguration("world").perform(context)], []
    if LaunchConfiguration("obstacle").perform(context) == "true":
        post = str(GAZEBO / "worlds/obstacle.sdf")
        world.append(post)
        x, y, z = ET.parse(post).findtext("./model/pose").split()[:3]  # create mengabaikan pose di dalam SDF
        obstacle = [Node(package="ros_gz_sim", executable="create", arguments=["-file", post, "-x", x, "-y", y, "-z", z])]
    return obstacle + [
        Node(package="moveo_moveit_config", executable="load_scene.py", arguments=world, output="screen"),
        Node(package="moveit_ros_move_group", executable="move_group", output="screen", parameters=[
            model, load(SHARE / "config/controllers.yaml"),
            {"planning_pipelines": ["ompl"], "default_planning_pipeline": "ompl",
             "ompl": load(SHARE / "config/ompl_planning.yaml"),
             "publish_robot_description_semantic": True,
             "trajectory_execution.allowed_start_tolerance": 0.02}]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(SHARE / "config/moveit.rviz")],
             parameters=[model], output="log", condition=IfCondition(LaunchConfiguration("rviz"))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="Jendela Gazebo"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("j4_geared", default_value="true"),
        DeclareLaunchArgument("world", default_value=str(GAZEBO / "worlds/moveo.sdf")),
        DeclareLaunchArgument("obstacle", default_value="false", description="Tambah tiang penghalang"),
        DeclareLaunchArgument("ik", default_value="", description="Ganti plugin IK dari kinematics.yaml"),
        IncludeLaunchDescription(str(GAZEBO / "launch/sim.launch.py"), launch_arguments={
            "world": LaunchConfiguration("world"), "gui": LaunchConfiguration("gui"), "j4_geared": LaunchConfiguration("j4_geared")}.items()),
        OpaqueFunction(function=nodes),
    ])
