"""Moveo di Gazebo: ros2 launch moveo_gazebo sim.launch.py [gui:=false] [j4_geared:=false] [control:=false] [world:=file.sdf]"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

OBJECTS = ["cube", "cylinder"]


def generate_launch_description():
    share = Path(get_package_share_directory("moveo_gazebo"))
    description_share = Path(get_package_share_directory("moveo_description"))
    gz_launch = Path(get_package_share_directory("ros_gz_sim")) / "launch/gz_sim.launch.py"
    sim_time = {"use_sim_time": True}
    description = Command(["xacro ", str(share / "urdf/moveo_gazebo.urdf.xacro"),
                           " j4_geared:=", LaunchConfiguration("j4_geared"),
                           " control:=", LaunchConfiguration("control")])
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("j4_geared", default_value="true"),
        DeclareLaunchArgument("control", default_value="true"),
        DeclareLaunchArgument("world", default_value=str(share / "worlds/moveo.sdf")),
        # agar Gazebo menemukan package://moveo_description/meshes
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(description_share.parent)),
        IncludeLaunchDescription(str(gz_launch), launch_arguments={
            "gz_args": [PythonExpression([f"'--gui-config {share}/config/gui.config ' if '", LaunchConfiguration("gui"),
                                          "' == 'true' else '-s '"]),
                        "-r ", LaunchConfiguration("world")],
            "on_exit_shutdown": "true"}.items()),
        IncludeLaunchDescription(
            str(Path(get_package_share_directory("moveo_control")) / "launch/controllers.launch.py"),
            condition=IfCondition(LaunchConfiguration("control"))),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[sim_time, {"robot_description": ParameterValue(description, value_type=str)}]),
        Node(package="ros_gz_sim", executable="create", arguments=["-topic", "robot_description", "-name", "moveo"]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", parameters=[sim_time],
             arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]),
        # Posisi benda sebagai /objects/<nama>/pose
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="object_bridge", parameters=[sim_time],
             arguments=[f"/model/{name}/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose" for name in OBJECTS],
             remappings=[(f"/model/{name}/pose", f"/objects/{name}/pose") for name in OBJECTS]),
        # tanpa controller, /joint_states datang langsung dari Gazebo
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="joint_state_bridge", parameters=[sim_time],
             arguments=["/moveo/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model"],
             remappings=[("/moveo/joint_states", "/joint_states")],
             condition=UnlessCondition(LaunchConfiguration("control"))),
    ])
