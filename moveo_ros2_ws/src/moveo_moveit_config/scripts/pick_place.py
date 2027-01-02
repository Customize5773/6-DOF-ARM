#!/usr/bin/env python3
"""Ambil benda di meja lalu letakkan di tempat lain, bolak-balik.

    ros2 run moveo_moveit_config pick_place.py cube -0.10 0.375 [--cycles 4]
X Y: tujuan di frame world [m]. Siklus genap mengembalikan benda ke posisi awalnya.
Posisi benda dibaca dari /objects/<nama>/pose, ukurannya dari planning scene.
"""
import argparse
import math
import sys
import time

import rclpy
from control_msgs.action import ParallelGripperCommand
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (AllowedCollisionEntry, AttachedCollisionObject, CollisionObject, Constraints, JointConstraint,
                             MoveItErrorCodes, PlanningScene, PlanningSceneComponents, PlanningSceneWorld)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPlanningScene, GetPositionIK
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

from move_to_pose import error_name, linear_request, pose_goal, quaternion, should_replan

OPENING = 0.080     # [CAD] bukaan = OPENING * cos(q)
FINGER_ARM = 0.040  # [CAD] ujung jari maju FINGER_ARM * sin(q) saat menutup
TIP = 0.0916        # [CAD] tool0 ke ujung jari saat terbuka
CLEARANCE = 0.008   # ujung jari di atas meja saat menjepit, lebih dari jarak aman 5 mm
LIFT = 0.08
CLOSED = 1.5
HOLD = 0.01         # setelah menjepit, perintah cukup sedikit melewati titik kontak agar jari tidak bergetar
SUPPORT = "table"
GRIPPER_LINKS = ["gripper_base", "link_6"] + [f"{s}_{p}" for s in ("left", "right") for p in ("gear", "pivot", "finger")]
ARM = [f"joint_{i}" for i in range(1, 7)]
OK = MoveItErrorCodes.SUCCESS


class TaskError(Exception):
    """Langkah gagal. Lengan berhenti di tempat."""


class PickPlace:
    def __init__(self, node, executor=None, log=print):
        self.node, self.executor, self.log = node, executor, log
        self.poses, self.topics, self.joints = {}, {}, {}
        self.held = None
        self.move_group = ActionClient(node, MoveGroup, "/move_action")
        self.execute = ActionClient(node, ExecuteTrajectory, "/execute_trajectory")
        self.gripper = ActionClient(node, ParallelGripperCommand, "/gripper_controller/gripper_cmd")
        self.clients = {t: node.create_client(t, n) for t, n in (
            (GetPlanningScene, "/get_planning_scene"), (ApplyPlanningScene, "/apply_planning_scene"),
            (GetCartesianPath, "/compute_cartesian_path"), (GetPositionIK, "/compute_ik"))}
        node.create_subscription(JointState, "/joint_states", lambda m: self.joints.update(zip(m.name, m.position)), 10)

    # ---- komunikasi
    def wait(self, future, seconds=180):
        rclpy.spin_until_future_complete(self.node, future, self.executor, seconds)
        if not future.done():
            raise TaskError("tidak ada jawaban dari ROS")
        return future.result()

    def call(self, request):
        client = next(c for t, c in self.clients.items() if isinstance(request, t.Request))
        if not client.wait_for_service(30):
            raise TaskError(f"{client.srv_name} tidak tersedia, apakah moveit.launch.py berjalan?")
        return self.wait(client.call_async(request))

    def send(self, client, goal):
        if not client.wait_for_server(30):
            raise TaskError("action server tidak tersedia, apakah moveit.launch.py berjalan?")
        handle = self.wait(client.send_goal_async(goal))
        if not handle.accepted:
            raise TaskError("goal ditolak")
        return self.wait(handle.get_result_async()).result

    def until(self, ready, seconds, message):
        end = time.monotonic() + seconds
        while not ready():
            if time.monotonic() > end:
                raise TaskError(message)
            rclpy.spin_once(self.node, executor=self.executor, timeout_sec=0.1)

    def object_pose(self, name):
        """Posisi terbaru benda."""
        if name not in self.topics:
            self.topics[name] = self.node.create_subscription(
                PoseStamped, f"/objects/{name}/pose", lambda m: self.poses.__setitem__(name, m.pose), qos_profile_sensor_data)
        self.poses.pop(name, None)
        self.until(lambda: name in self.poses, 20, f"posisi {name} tidak diterima di /objects/{name}/pose")
        return self.poses[name]

    # ---- planning scene
    def scene(self, components):
        return self.call(GetPlanningScene.Request(components=PlanningSceneComponents(components=components))).scene

    def apply(self, **fields):
        scene = PlanningScene(is_diff=True, **fields)
        scene.robot_state.is_diff = True
        if not self.call(ApplyPlanningScene.Request(scene=scene)).success:
            raise TaskError("planning scene ditolak")

    def refresh(self):
        """Samakan posisi benda di planning scene dengan kenyataan. Hasil: benda di scene menurut nama."""
        objects = {o.id: o for o in self.scene(PlanningSceneComponents.WORLD_OBJECT_GEOMETRY).world.collision_objects}
        published = {n.split("/")[2] for n, _ in self.node.get_topic_names_and_types() if n.startswith("/objects/")}
        moved = []
        for name in published & objects.keys():
            item = CollisionObject(id=name, operation=CollisionObject.MOVE, pose=self.object_pose(name))
            item.header.frame_id = "world"
            moved.append(item)
        if moved:
            self.apply(world=PlanningSceneWorld(collision_objects=moved))
        return objects

    def attach(self, name, attached=True):
        item = AttachedCollisionObject(link_name="tool0", touch_links=GRIPPER_LINKS)
        item.object.id = name
        item.object.operation = CollisionObject.ADD if attached else CollisionObject.REMOVE
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [item]
        if not self.call(ApplyPlanningScene.Request(scene=scene)).success:
            raise TaskError("planning scene ditolak")

    def allow_support(self, name, allowed):
        """Benda yang dipegang boleh menyentuh meja hanya saat diangkat dan diletakkan.
        Matriks pada diff menggantikan seluruh matriks lama, jadi dikirim utuh."""
        acm = self.scene(PlanningSceneComponents.ALLOWED_COLLISION_MATRIX).allowed_collision_matrix
        for n in (name, SUPPORT):
            if n not in acm.entry_names:
                acm.entry_names.append(n)
                for row in acm.entry_values:
                    row.enabled.append(False)
                acm.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(acm.entry_names)))
        i, j = acm.entry_names.index(name), acm.entry_names.index(SUPPORT)
        acm.entry_values[i].enabled[j] = acm.entry_values[j].enabled[i] = allowed
        self.apply(allowed_collision_matrix=acm)

    # ---- gerak
    def move(self, step, attempt):
        """attempt() menghasilkan (kode, detik). Diulang hanya bila lintasan ditolak cepat, atau sekali bila controller
        berhenti di tengah jalan; lintasan baru selalu direncanakan dari posisi sekarang."""
        stopped = 0
        for _ in range(4):
            code, seconds = attempt()
            if code == OK:
                return
            stopped += code == MoveItErrorCodes.CONTROL_FAILED
            if stopped > 1 or not (code == MoveItErrorCodes.CONTROL_FAILED or should_replan(code, seconds)):
                break
            self.log(f"  {step}: {error_name(code)}, direncanakan ulang")
            self.check_held(step)
        raise TaskError(f"{step}: {error_name(code)}")

    def above(self, x, y, z, yaw):
        """Sudut joint di LIFT di atas titik itu, yang jalur lurus turunnya terbukti bebas. None bila tidak ada.
        Dihitung dari bawah ke atas, karena pose atas yang sama bisa dicapai dengan pergelangan yang menabrak saat turun."""
        now = [self.joints[j] for j in ARM]
        flip = now[:3] + [now[3] - math.copysign(math.pi, now[3]), -now[4], now[5] - math.copysign(math.pi, now[5])]
        for seed in (now, flip):
            request = GetPositionIK.Request()
            ik = request.ik_request
            ik.group_name, ik.avoid_collisions = "arm", True
            ik.robot_state.is_diff = True
            ik.robot_state.joint_state = JointState(name=ARM, position=seed)
            ik.pose_stamped.header.frame_id = "world"
            p = ik.pose_stamped.pose
            p.position.x, p.position.y, p.position.z, p.orientation = float(x), float(y), float(z), quaternion(0, 180, yaw)
            ik.timeout.nanosec = 200_000_000
            answer = self.call(request)
            if answer.error_code.val != OK:
                continue
            up = linear_request([x, y, z + LIFT], quaternion(0, 180, yaw))
            found = dict(zip(answer.solution.joint_state.name, answer.solution.joint_state.position))
            up.start_state.joint_state = JointState(name=ARM, position=[found[j] for j in ARM])
            path = self.call(up)
            if path.error_code.val == OK and path.fraction > 0.999:
                end = path.solution.joint_trajectory
                return dict(zip(end.joint_names, end.points[-1].positions))
        return None

    def free(self, step, joints):
        goal = pose_goal([0, 0, 0], quaternion(0, 0, 0))
        goal.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=j, position=a, tolerance_above=1e-3, tolerance_below=1e-3, weight=1.0)
            for j, a in joints.items()])]

        def attempt():
            start = time.monotonic()
            return self.send(self.move_group, goal).error_code.val, time.monotonic() - start
        self.move(step, attempt)

    def line(self, step, x, y, z, yaw):
        def attempt():
            path = self.call(linear_request([x, y, z], quaternion(0, 180, yaw)))
            if path.error_code.val != OK or path.fraction < 0.999:
                raise TaskError(f"{step}: garis lurus hanya bisa dilalui {max(path.fraction, 0) * 100:.0f}%")
            return self.send(self.execute, ExecuteTrajectory.Goal(trajectory=path.solution)).error_code.val, math.inf
        self.move(step, attempt)

    def grip(self, angle):
        goal = ParallelGripperCommand.Goal()
        goal.command.name, goal.command.position = ["gripper_joint"], [float(angle)]
        self.send(self.gripper, goal)
        self.joints.clear()
        self.until(lambda: "gripper_joint" in self.joints, 20, "/joint_states tidak diterima")
        return OPENING * math.cos(self.joints["gripper_joint"])

    def check_held(self, step, tool=None):
        """Benda masih di antara jari? tool: posisi tool0 yang dituju."""
        if not self.held:
            return
        name, width = self.held["name"], self.held["width"]
        self.joints.clear()
        self.until(lambda: "gripper_joint" in self.joints, 20, "/joint_states tidak diterima")
        gap = OPENING * math.cos(self.joints["gripper_joint"])
        p = self.object_pose(name).position
        off = 0 if tool is None else math.dist((p.x, p.y, p.z), [t + d for t, d in zip(tool, self.held["offset"])])
        if abs(gap - width) > 0.004 or off > 0.010:
            raise TaskError(f"{step}: {name} lepas dari gripper (bukaan {gap * 1000:.0f} mm, meleset {off * 1000:.0f} mm)")

    # ---- tugas
    def grasp(self, name):
        """Pose jepit dari posisi dan ukuran benda sekarang: x, y, z tool0, yaw [derajat], lebar."""
        objects = self.refresh()
        if name not in objects:
            raise TaskError(f"{name} tidak ada di planning scene")
        shape = objects[name].primitives[0]
        if shape.type == SolidPrimitive.BOX:
            width, _, height = shape.dimensions
        else:
            height, width = shape.dimensions[0], 2 * shape.dimensions[1]
        pose = self.object_pose(name)
        q = pose.orientation
        turn = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
        # sisi kotak berulang tiap 90 derajat, silinder bebas
        yaw = 90 + ((turn + 45) % 90 - 45 if shape.type == SolidPrimitive.BOX else 0)
        if width > OPENING - 0.015:
            raise TaskError(f"{name} terlalu lebar untuk gripper")
        z = pose.position.z - height / 2 + CLEARANCE + TIP + FINGER_ARM * math.sin(math.acos(width / OPENING))
        return pose.position.x, pose.position.y, z, yaw, width

    def occupied(self, name, x, y):
        """Nama benda yang menempati x, y. Perkiraan dengan lingkaran yang melingkupi tiap benda."""
        def radius(item):
            shape = item.primitives[0]
            return shape.dimensions[1] if shape.type == SolidPrimitive.CYLINDER else math.hypot(*shape.dimensions[:2]) / 2
        objects = {k: v for k, v in self.refresh().items() if k not in (SUPPORT, "ground_plane")}
        for other, item in objects.items():
            p = self.poses[other].position if other in self.poses else item.pose.position
            if other != name and math.hypot(p.x - x, p.y - y) < radius(item) + radius(objects[name]):
                return other
        return None

    def pick(self, name, target=None):
        if self.held:
            raise TaskError(f"gripper masih memegang {self.held['name']}")
        self.grip(0)
        x, y, z, yaw, width = self.grasp(name)
        if target and self.occupied(name, *target):
            raise TaskError(f"tujuan sudah ditempati {self.occupied(name, *target)}")
        if target and not self.above(*target, z, yaw):
            raise TaskError("tujuan di luar jangkauan, atau terlalu dekat dengan benda lain")
        approach = self.above(x, y, z, yaw)
        if not approach:
            raise TaskError(f"{name} di luar jangkauan, atau terlalu dekat dengan benda lain")
        self.free("mendekat", approach)
        self.line("turun", x, y, z, yaw)
        gap = self.grip(CLOSED)
        if abs(gap - width) > 0.004:
            raise TaskError(f"menjepit: bukaan jari {gap * 1000:.0f} mm, seharusnya {width * 1000:.0f} mm. Benda tidak terjepit")
        self.grip(math.acos(min(gap / OPENING, 1)) + HOLD)
        self.refresh()
        p = self.object_pose(name).position
        self.held = {"name": name, "width": width, "z": z, "yaw": yaw, "offset": (p.x - x, p.y - y, p.z - z)}
        self.attach(name)
        self.allow_support(name, True)
        self.line("mengangkat", x, y, z + LIFT, yaw)
        self.allow_support(name, False)
        self.check_held("mengangkat", (x, y, z + LIFT))

    def place(self, x, y):
        """Letakkan di x, y. Hasil: galat posisi [m]."""
        held = self.held
        name, z, yaw = held["name"], held["z"], held["yaw"]
        tx, ty = x - held["offset"][0], y - held["offset"][1]
        self.allow_support(name, True)
        approach = self.above(tx, ty, z + 0.001, yaw)
        self.allow_support(name, False)
        if not approach:
            raise TaskError(f"memindahkan: tujuan terhalang, {name} masih dipegang")
        self.free("memindahkan", approach)
        self.check_held("memindahkan", (tx, ty, z + LIFT + 0.001))
        p = self.object_pose(name).position   # koreksi bila benda bergeser sedikit di gripper
        tx, ty = tx + x - p.x, ty + y - p.y
        self.allow_support(name, True)
        self.line("menurunkan", tx, ty, z + 0.001, yaw)
        self.grip(0)
        self.held = None
        self.attach(name, False)
        self.allow_support(name, False)
        self.refresh()
        self.line("mundur", tx, ty, z + LIFT, yaw)
        p = self.object_pose(name).position
        return math.hypot(p.x - x, p.y - y)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("object", help="cube atau cylinder")
    parser.add_argument("xy", type=float, nargs=2)
    parser.add_argument("--cycles", type=int, default=1)
    args = parser.parse_args()
    rclpy.init()
    task = PickPlace(rclpy.create_node("pick_place"))
    try:
        start = task.object_pose(args.object).position
        goals = [tuple(args.xy), (start.x, start.y)]
        for i in range(args.cycles):
            x, y = goals[i % 2]
            task.pick(args.object, (x, y))
            error = task.place(x, y)
            print(f"Siklus {i + 1}/{args.cycles}: {args.object} di ({x:.3f}, {y:.3f}), galat {error * 1000:.1f} mm", flush=True)
    except TaskError as e:
        sys.exit(f"GAGAL {e}")
    print("Hasil: SUCCESS")


if __name__ == "__main__":
    main()
