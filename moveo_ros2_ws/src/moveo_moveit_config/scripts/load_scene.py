#!/usr/bin/env python3
"""Masukkan benda dari berkas SDF Gazebo ke planning scene MoveIt, sehingga keduanya memakai satu sumber ukuran.

    ros2 run moveo_moveit_config load_scene.py world.sdf [model.sdf ...]
Hanya kotak, silinder, dan lantai. Posisi benda adalah posisi awal di SDF, tidak mengikuti benda yang tergeser.
"""
import math
import sys
import xml.etree.ElementTree as ET

import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, LinkPadding, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.utilities import remove_ros_args
from shape_msgs.msg import SolidPrimitive

from move_to_pose import quaternion

GROUND_GAP = 0.005  # kaki papan berdiri tepat di z = 0, jadi lantai diturunkan agar tidak dianggap bertabrakan


def objects(path):
    for model in ET.parse(path).getroot().iter("model"):
        name = model.get("name")
        if model.find(".//link/pose") is not None or model.find(".//collision/pose") is not None:
            sys.exit(f"{path}: {name} memakai pose di dalam model, belum didukung")
        pose = [float(x) for x in model.findtext("pose", "0 0 0 0 0 0").split()]
        item = CollisionObject(id=name, operation=CollisionObject.ADD)
        item.header.frame_id = "world"
        for geometry in model.iterfind("./link/collision/geometry"):
            shape = geometry[0]
            if shape.tag == "box":
                solid = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(x) for x in shape.findtext("size").split()])
            elif shape.tag == "cylinder":
                solid = SolidPrimitive(type=SolidPrimitive.CYLINDER,
                                       dimensions=[float(shape.findtext("length")), float(shape.findtext("radius"))])
            elif shape.tag == "plane":
                solid = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[3.0, 3.0, 0.1])
                pose[2] -= 0.05 + GROUND_GAP
            else:
                sys.exit(f"{path}: bentuk {shape.tag} pada {name} belum didukung")
            item.primitives.append(solid)
            item.primitive_poses.append(Pose(orientation=quaternion(0, 0, 0)))
        item.pose.position.x, item.pose.position.y, item.pose.position.z = pose[:3]
        item.pose.orientation = quaternion(*map(math.degrees, pose[3:]))
        yield item


def main():
    paths = remove_ros_args(sys.argv)[1:]
    if not paths:
        sys.exit(__doc__)
    scene = PlanningScene(is_diff=True)
    scene.robot_state.is_diff = True
    scene.world.collision_objects = [o for p in paths for o in objects(p)]
    # Papan dasar diam dan memang menempel lantai, jadi tidak perlu jarak aman
    scene.link_padding = [LinkPadding(link_name="base_link", padding=0.0)]
    rclpy.init()
    node = rclpy.create_node("load_scene")
    client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    if not client.wait_for_service(60):
        sys.exit("move_group tidak berjalan")
    future = client.call_async(ApplyPlanningScene.Request(scene=scene))
    rclpy.spin_until_future_complete(node, future, timeout_sec=10)
    if not (future.done() and future.result().success):
        sys.exit("planning scene ditolak")
    print("Planning scene:", ", ".join(o.id for o in scene.world.collision_objects))


if __name__ == "__main__":
    main()
