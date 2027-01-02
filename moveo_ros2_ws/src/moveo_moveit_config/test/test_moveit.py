"""Uji MoveIt 2 dengan Gazebo: FK, IK, tabrakan, target yang tidak valid, dan gerak ke pose end-effector."""
import sys
import time
from pathlib import Path

import numpy as np
import pytest
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, PlanningSceneComponents, RobotState
from moveit_msgs.srv import GetPlanningScene, GetPositionFK, GetPositionIK, GetStateValidity
from rclpy.action import ActionClient
from rclpy.duration import Duration

PKG = Path(__file__).resolve().parent.parent
sys.path += [str(PKG / "scripts"), str(PKG.parent / "moveo_gazebo/test")]
from move_to_pose import error_name, pose_goal, quaternion  # noqa: E402
from moveit_msgs.action import MoveGroup  # noqa: E402
from sim import ARM, JOINTS, STANDBY, UPRIGHT, Sim  # noqa: E402

OK = MoveItErrorCodes.SUCCESS
LIMIT = np.array([JOINTS[j]["upper"] - 0.03 for j in ARM])


def rotation(axis, angle):
    x, y, z = axis
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K


def fk(q):
    """FK terpisah dari MoveIt, langsung dari joints.yaml: posisi dan rotasi tool0 di frame world."""
    p, R = np.array([0, 0, 0.08]), np.eye(3)
    for name, angle in zip(ARM, q):
        p = p + R @ JOINTS[name]["xyz"]
        R = R @ rotation(JOINTS[name]["axis"], angle)
    return p + R @ JOINTS["tool0"]["xyz"], R


def exact_ik(p, R):
    """Semua solusi IK (maksimal 8) di dalam batas joint. Bisa eksak karena sumbu J4-J6 berpotongan di satu titik.
    Tidak berlaku tepat di singularitas (J3 = 0, J5 = 0, pose tegak)."""
    (h, a, b), tool = [JOINTS[f"joint_{i}"]["xyz"][2] for i in (2, 3, 4)], JOINTS["joint_6"]["xyz"][2] + JOINTS["tool0"]["xyz"][2]
    x, y, z = p - R[:, 2] * tool - [0, 0, 0.08 + h]
    solutions = []
    for q1, r in ((np.arctan2(y, x), np.hypot(x, y)), (np.arctan2(-y, -x), -np.hypot(x, y))):
        c = (r * r + z * z - a * a - b * b) / (2 * a * b)
        if abs(c) > 1:
            continue
        for q3 in (np.arccos(c), -np.arccos(c)):
            q2 = np.arctan2(r, z) - np.arctan2(b * np.sin(q3), a + b * np.cos(q3))
            W = (rotation([0, 0, 1], q1) @ rotation([0, 1, 0], q2 + q3)).T @ R
            for s in (1, -1):
                q5 = s * np.arccos(np.clip(W[2, 2], -1, 1))
                q = np.array([q1, q2, q3, np.arctan2(s * W[1, 2], s * W[0, 2]), q5, np.arctan2(s * W[2, 1], -s * W[2, 0])])
                q = (q + np.pi) % (2 * np.pi) - np.pi
                if (np.abs(q) < LIMIT + 0.01).all():
                    solutions.append(q)
    return solutions


def matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def pose_error(a, b):
    """Selisih posisi [m] dan sudut [rad]."""
    return np.linalg.norm(a[0] - b[0]), np.arccos(np.clip((np.trace(a[1].T @ b[1]) - 1) / 2, -1, 1))


class MoveIt(Sim):
    def __init__(self, domain, log, *args):
        super().__init__(domain, log, *args, launch=("moveo_moveit_config", "moveit.launch.py"))
        self.group = ActionClient(self.node, MoveGroup, "/move_action")
        self.services = {t: self.node.create_client(t, n) for t, n in (
            (GetPositionFK, "/compute_fk"), (GetPositionIK, "/compute_ik"), (GetStateValidity, "/check_state_validity"),
            (GetPlanningScene, "/get_planning_scene"))}

    def scene(self, *names, timeout=40):
        """Planning scene, setelah semua benda `names` masuk."""
        components = PlanningSceneComponents(components=PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
                                             | PlanningSceneComponents.LINK_PADDING_AND_SCALING)
        end = time.monotonic() + timeout
        while True:
            scene = self.call(GetPlanningScene.Request(components=components)).scene
            if set(names) <= {o.id for o in scene.world.collision_objects}:
                return scene
            assert time.monotonic() < end, f"planning scene tidak lengkap, lihat {self.log.name}"
            time.sleep(0.2)

    def call(self, request):
        client = next(c for t, c in self.services.items() if isinstance(request, t.Request))
        assert client.wait_for_service(40), f"move_group tidak aktif, lihat {self.log.name}"
        return self.wait(client.call_async(request))

    def state(self, q):
        s = RobotState(is_diff=True)
        s.joint_state.name, s.joint_state.position = ARM, [float(x) for x in q]
        return s

    def moveit_fk(self, q):
        r = GetPositionFK.Request(fk_link_names=["tool0"], robot_state=self.state(q))
        r.header.frame_id = "world"
        pose = self.call(r).pose_stamped[0].pose
        return np.array([pose.position.x, pose.position.y, pose.position.z]), matrix(pose.orientation)

    def ik(self, pose, seed=STANDBY, timeout=0.1, collisions=True):
        """pose: PoseStamped. Hasil: error_code, sudut joint."""
        request = GetPositionIK.Request()
        request.ik_request.group_name = "arm"
        request.ik_request.robot_state = self.state(seed)
        request.ik_request.avoid_collisions = collisions
        request.ik_request.pose_stamped = pose
        request.ik_request.timeout = Duration(seconds=timeout).to_msg()
        r = self.call(request)
        joints = dict(zip(r.solution.joint_state.name, r.solution.joint_state.position))
        return r.error_code.val, np.array([joints.get(j, np.nan) for j in ARM])

    def valid(self, q):
        return self.call(GetStateValidity.Request(robot_state=self.state(q), group_name="arm")).valid

    def go(self, xyz, rpy, **kw):
        return self.send(self.group, pose_goal(xyz, quaternion(*rpy), **kw)).error_code.val


def stamped(xyz, q):
    p = PoseStamped()
    p.header.frame_id = "world"
    p.pose.position.x, p.pose.position.y, p.pose.position.z = map(float, xyz)
    p.pose.orientation = q
    return p


def from_rotation(R):
    """Rotasi ke quaternion lewat vektor eigen (aman di semua sudut)."""
    from geometry_msgs.msg import Quaternion
    K = np.array([[R[0, 0] - R[1, 1] - R[2, 2], 0, 0, 0],
                  [R[0, 1] + R[1, 0], R[1, 1] - R[0, 0] - R[2, 2], 0, 0],
                  [R[0, 2] + R[2, 0], R[1, 2] + R[2, 1], R[2, 2] - R[0, 0] - R[1, 1], 0],
                  [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1], np.trace(R)]]) / 3
    x, y, z, w = np.linalg.eigh(K)[1][:, -1]
    return Quaternion(x=float(x), y=float(y), z=float(z), w=float(w))


@pytest.fixture(scope="module")
def moveit(tmp_path_factory):
    m = MoveIt(66, tmp_path_factory.mktemp("sim") / "moveit.log", "rviz:=false")
    m.scene("table", "cube", "cylinder", "ground_plane")
    yield m
    m.close()


def test_fk_matches_model(moveit):
    rng = np.random.default_rng(1)
    errors = [pose_error(moveit.moveit_fk(q), fk(q)) for q in [UPRIGHT, STANDBY, *rng.uniform(-LIMIT, LIMIT, (50, 6))]]
    print("galat FK terbesar", np.max(errors, axis=0))
    assert np.max(errors) < 1e-5


def test_ik_finds_reachable_poses(moveit):
    """Pose dari konfigurasi acak yang bebas tabrakan: IK harus menemukan jawaban yang benar."""
    rng = np.random.default_rng(2)
    poses = [q for q in rng.uniform(-LIMIT, LIMIT, (110, 6)) if moveit.valid(q)][:100]
    found = 0
    for q in poses:
        code, solution = moveit.ik(stamped(fk(q)[0], from_rotation(fk(q)[1])))
        if code == OK:
            found += 1
            position, angle = pose_error(fk(solution), fk(q))
            assert position < 1e-4 and angle < 1e-3
            assert (np.abs(solution) <= LIMIT + 0.031).all()  # IK memakai batas URDF; margin 0,02 rad diterapkan perencana
    print(f"IK berhasil {found}/{len(poses)}")
    assert found == len(poses)


def test_exact_ik_and_grasp_range():
    """IK eksak (pembanding) benar, dan kubus di meja berada di dalam jangkauan jepit tegak."""
    rng = np.random.default_rng(0)
    for q in rng.uniform(-LIMIT, LIMIT, (300, 6)):
        solutions = exact_ik(*fk(q))
        assert min(np.abs(s - q).max() for s in solutions) < 1e-6
        assert max(pose_error(fk(s), fk(q))[0] for s in solutions) < 1e-9
    down = matrix(quaternion(0, 180, 90))
    reach = [r for r in np.arange(0.2, 0.6, 0.002) if exact_ik(np.array([0, r, 0.165]), down)]
    print(f"jepit tegak di meja: radius {min(reach):.3f}-{max(reach):.3f} m")
    assert min(reach) < 0.37 and max(reach) > 0.41


def test_ik_rejects_invalid_targets(moveit):
    down = quaternion(0, 180, 0)
    assert moveit.ik(stamped([0.9, 0, 0.3], down))[0] == MoveItErrorCodes.NO_IK_SOLUTION       # terlalu jauh
    assert moveit.ik(stamped([0.1, 0, 0.3], down))[0] == MoveItErrorCodes.NO_IK_SOLUTION       # terlalu dekat badan
    inside_board = stamped([0.345, 0, 0.12], down)                                            # jari menembus papan
    assert moveit.ik(inside_board, collisions=False)[0] == OK
    assert moveit.ik(inside_board)[0] == MoveItErrorCodes.NO_IK_SOLUTION


def test_self_collision_matrix(moveit):
    assert moveit.valid(UPRIGHT) and moveit.valid(STANDBY)
    assert not moveit.valid([0, 1.45, 1.28, 0, 0, 0])   # pose yang di Gazebo menabrak papan (PHASE 03)


@pytest.mark.parametrize("xyz,rpy", [
    ([0.38, 0.0, 0.22], [0, 180, 0]), ([0.0, 0.388, 0.25], [0, 180, 90]), ([0.28, -0.25, 0.40], [0, 150, -42]),
    ([0.35, 0.15, 0.50], [0, 90, 45]), ([-0.1, 0.36, 0.25], [15, 165, 90])],
    ids=["depan", "atas-kubus", "kanan-miring", "mendatar", "kiri-putar"])
def test_moves_to_pose_in_gazebo(moveit, xyz, rpy):
    """Target pose dikirim ke MoveIt, lalu posisi nyata di Gazebo dibandingkan dengan target."""
    code = moveit.go(xyz, rpy)
    assert code == OK, error_name(code)
    _, q, _ = moveit.record(0.5)
    target = np.array(xyz), matrix(quaternion(*rpy))
    position, angle = pose_error(fk(q[-1][moveit.column(ARM)]), target)
    print(f"galat {position * 1000:.2f} mm, {np.degrees(angle):.2f} derajat")
    assert position < 0.002 and angle < 0.02


@pytest.mark.parametrize("angle", [1.19, 1.5, 0.0])
def test_gripper_through_moveit(moveit, angle):
    goal = MoveGroup.Goal()
    goal.request.group_name = "gripper"
    goal.request.allowed_planning_time = 2.0
    goal.request.max_velocity_scaling_factor = goal.request.max_acceleration_scaling_factor = 1.0
    goal.request.start_state.is_diff = True
    goal.request.goal_constraints = [Constraints(joint_constraints=[JointConstraint(
        joint_name="gripper_joint", position=angle, tolerance_above=0.001, tolerance_below=0.001, weight=1.0)])]
    goal.planning_options.planning_scene_diff.is_diff = True
    goal.planning_options.planning_scene_diff.robot_state.is_diff = True
    code = moveit.send(moveit.group, goal).error_code.val
    assert code == OK, error_name(code)
    _, q, _ = moveit.record(0.5)
    assert abs(q[-1][moveit.column(["gripper_joint"])[0]] - angle) < 0.01


def test_unreachable_goal_is_rejected(moveit):
    _, before, _ = moveit.record(0.1)
    assert moveit.go([0.9, 0, 0.3], [0, 180, 0]) != OK
    _, after, _ = moveit.record(0.1)
    assert np.abs(after[-1] - before[-1]).max() < 1e-3
