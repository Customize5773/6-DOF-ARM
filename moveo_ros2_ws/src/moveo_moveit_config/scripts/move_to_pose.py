#!/usr/bin/env python3
"""Gerakkan tool0 ke sebuah pose lewat MoveIt.

    ros2 run moveo_moveit_config move_to_pose.py X Y Z [ROLL PITCH YAW] [--linear] [--plan-only]
Meter terhadap frame world, sudut dalam derajat. Bawaan 0 180 0: gripper menghadap ke bawah.
--linear: ujung lengan bergerak lurus. Tanpa itu lintasannya bebas, asal tidak menabrak.
"""
import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Pose, Quaternion
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import Constraints, MoveItErrorCodes, OrientationConstraint, PositionConstraint
from moveit_msgs.srv import GetCartesianPath
from rclpy.action import ActionClient
from shape_msgs.msg import SolidPrimitive


def quaternion(roll, pitch, yaw):
    """Derajat, urutan rpy URDF (putar terhadap sumbu tetap X, Y, Z)."""
    (cr, sr), (cp, sp), (cy, sy) = ((math.cos(math.radians(a) / 2), math.sin(math.radians(a) / 2))
                                    for a in (roll, pitch, yaw))
    return Quaternion(x=sr * cp * cy - cr * sp * sy, y=cr * sp * cy + sr * cp * sy,
                      z=cr * cp * sy - sr * sp * cy, w=cr * cp * cy + sr * sp * sy)


def pose_goal(xyz, orientation, speed=0.5, plan_only=False):
    """Goal MoveGroup untuk tool0, toleransi 1 mm dan 0,01 rad."""
    region = PositionConstraint(link_name="tool0", weight=1.0)
    region.header.frame_id = "world"
    region.constraint_region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.001])]
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, xyz)
    pose.orientation.w = 1.0
    region.constraint_region.primitive_poses = [pose]
    direction = OrientationConstraint(link_name="tool0", orientation=orientation, weight=1.0,
                                      absolute_x_axis_tolerance=0.01, absolute_y_axis_tolerance=0.01,
                                      absolute_z_axis_tolerance=0.01)
    direction.header.frame_id = "world"
    goal = MoveGroup.Goal()
    goal.request.group_name = "arm"
    goal.request.num_planning_attempts = 5
    goal.request.allowed_planning_time = 5.0
    goal.request.max_velocity_scaling_factor = goal.request.max_acceleration_scaling_factor = speed
    goal.request.start_state.is_diff = True
    goal.request.goal_constraints = [Constraints(position_constraints=[region], orientation_constraints=[direction])]
    goal.planning_options.plan_only = plan_only
    goal.planning_options.planning_scene_diff.is_diff = True
    goal.planning_options.planning_scene_diff.robot_state.is_diff = True
    return goal


def linear_request(xyz, orientation, speed=0.5):
    """Garis lurus tool0 dari posisi sekarang. Periksa `fraction` pada jawabannya: di bawah 1 berarti terhalang."""
    request = GetCartesianPath.Request(
        group_name="arm", link_name="tool0", max_step=0.005, revolute_jump_threshold=0.2, avoid_collisions=True,
        max_velocity_scaling_factor=speed, max_acceleration_scaling_factor=speed)
    request.header.frame_id = "world"
    request.start_state.is_diff = True
    pose = Pose(orientation=orientation)
    pose.position.x, pose.position.y, pose.position.z = map(float, xyz)
    request.waypoints = [pose]
    return request


def should_replan(code, seconds):
    """Lintasan acak sesekali menyerempet jarak aman lalu ditolak pemeriksa akhir sebelum lengan bergerak: layak diulang.
    Target mustahil berkode sama, tetapi menghabiskan seluruh waktu perencanaan (5 s)."""
    return code == MoveItErrorCodes.FAILURE and seconds < 4.5


def error_name(code):
    return next((k for k, v in vars(type(MoveItErrorCodes)).get("_Metaclass_MoveItErrorCodes__constants", {}).items()
                 if v == code), str(code))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("xyz", type=float, nargs=3)
    parser.add_argument("rpy", type=float, nargs="*", default=[0.0, 180.0, 0.0])
    parser.add_argument("--linear", action="store_true")
    parser.add_argument("--plan-only", action="store_true")
    args = parser.parse_args()
    if len(args.rpy) != 3:
        parser.error("isi ketiga sudut ROLL PITCH YAW, atau tidak sama sekali")

    rclpy.init()
    node = rclpy.create_node("move_to_pose")
    client = ActionClient(node, *((ExecuteTrajectory, "/execute_trajectory") if args.linear else (MoveGroup, "/move_action")))
    if not client.wait_for_server(10):
        sys.exit("move_group tidak berjalan")
    if args.linear:
        service = node.create_client(GetCartesianPath, "/compute_cartesian_path")
        service.wait_for_service()
        future = service.call_async(linear_request(args.xyz, quaternion(*args.rpy)))
        rclpy.spin_until_future_complete(node, future)
        path = future.result()
        print(f"Garis lurus yang bisa dilalui: {max(path.fraction, 0) * 100:.0f}%")
        if path.error_code.val != MoveItErrorCodes.SUCCESS or path.fraction < 0.999:
            sys.exit("Hasil: tidak dijalankan, garis terhalang, di luar jangkauan, atau melewati singularitas")
        if args.plan_only:
            return
        goal = ExecuteTrajectory.Goal(trajectory=path.solution)
    else:
        goal = pose_goal(args.xyz, quaternion(*args.rpy), plan_only=args.plan_only)
    for _ in range(3):
        start = time.monotonic()
        future = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, future)
        if not future.result().accepted:
            sys.exit("goal ditolak")
        result = future.result().get_result_async()
        rclpy.spin_until_future_complete(node, result)
        code = result.result().result.error_code.val
        if not should_replan(code, time.monotonic() - start):
            break
    print("Hasil:", error_name(code))
    sys.exit(code != MoveItErrorCodes.SUCCESS)


if __name__ == "__main__":
    main()
