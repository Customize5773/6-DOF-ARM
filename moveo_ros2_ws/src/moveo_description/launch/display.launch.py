"""Tampilkan model di RViz: ros2 launch moveo_description display.launch.py [gui:=false] [j4_geared:=false]"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("moveo_description")
    gui = LaunchConfiguration("gui")
    description = Command([
        "xacro ", PathJoinSubstitution([share, "urdf", "moveo.urdf.xacro"]),
        " j4_geared:=", LaunchConfiguration("j4_geared")])
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="Slider joint"),
        DeclareLaunchArgument("j4_geared", default_value="true"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": ParameterValue(description, value_type=str)}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             condition=IfCondition(gui)),
        Node(package="joint_state_publisher", executable="joint_state_publisher",
             condition=UnlessCondition(gui)),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", PathJoinSubstitution([share, "rviz", "moveo.rviz"])]),
    ])
