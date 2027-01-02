"""Uji perencanaan gerak: planning scene, penghindaran tabrakan, gerak lurus, waktu lintasan, rencana vs Gazebo."""
import time

import numpy as np
import pytest
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, LinkPadding, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath
from rclpy.action import ActionClient
from test_moveit import OK, MoveIt, error_name, fk, matrix, pose_error, pose_goal, quaternion, stamped
from move_to_pose import linear_request, should_replan
from sim import ARM, JOINTS, STANDBY, UPRIGHT, duration

FRONT = [0.38, 0, 0.22], [0, 180, 0]
CUBE = [0, 0.388, 0.25], [0, 180, 90]
VELOCITY = np.array([0.9 * JOINTS[j]["velocity"] for j in ARM])
ACCELERATION = np.array([JOINTS[j]["acceleration"] for j in ARM])


class Planner(MoveIt):
    def __init__(self, domain, log, *args):
        super().__init__(domain, log, *args)
        self.services[ApplyPlanningScene] = self.node.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.services[GetCartesianPath] = self.node.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.replans = 0
        self.executor_client = ActionClient(self.node, ExecuteTrajectory, "/execute_trajectory")

    def request(self, client, goal):
        """Kirim goal, rekam selama berjalan, tambah 0,3 s agar lengan diam."""
        self.lag = []
        result = self.send(client, goal)
        samples = self.samples
        self.record(0.3)
        self.samples = samples + self.samples
        return result

    def to(self, target, **kw):
        xyz, rpy = target
        for _ in range(3):
            start = time.monotonic()
            result = self.request(self.group, pose_goal(xyz, quaternion(*rpy), **kw))
            if not should_replan(result.error_code.val, time.monotonic() - start):
                break
            self.replans += 1
        return result

    def to_joints(self, q, speed=0.5, plan_only=False):
        goal = pose_goal([0, 0, 0], quaternion(0, 0, 0), speed, plan_only)
        goal.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=j, position=float(x), tolerance_above=1e-3, tolerance_below=1e-3, weight=1.0)
            for j, x in zip(ARM, q)])]
        return self.request(self.group, goal)

    def line(self, xyz, rpy):
        return self.call(linear_request(xyz, quaternion(*rpy)))

    def padding(self, value):
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.link_padding = [LinkPadding(link_name=p.link_name, padding=value) for p in self.scene().link_padding
                              if p.link_name != "base_link"]
        assert self.call(ApplyPlanningScene.Request(scene=scene)).success

    def collisions(self, path):
        """Banyaknya titik pada path yang benar-benar bertabrakan (tanpa jarak aman)."""
        self.padding(0.0)
        try:
            return sum(not self.valid(q) for q in path)
        finally:
            self.padding(0.005)

    def actual(self):
        t, q, _ = self.data()
        return t - t[0], q[:, self.column(ARM)]


def points(trajectory):
    """t, posisi, kecepatan, percepatan dari RobotTrajectory."""
    t = trajectory.joint_trajectory
    order = [t.joint_names.index(j) for j in ARM]
    seconds = np.array([p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in t.points])
    return seconds, *(np.array([getattr(p, k) for p in t.points])[:, order] for k in ("positions", "velocities", "accelerations"))


def straight(a, b, step=0.01):
    return np.linspace(a, b, int(np.abs(np.subtract(b, a)).max() / step) + 2)


def dense(trajectory, step=0.01):
    q = points(trajectory)[1]
    return np.concatenate([straight(a, b, step) for a, b in zip(q, q[1:])])


def check_limits(trajectory, speed):
    t, q, v, a = points(trajectory)
    assert (np.diff(t) > 0).all()
    assert (np.abs(v) <= speed * VELOCITY * 1.01).all(), np.abs(v).max(0) / VELOCITY
    assert (np.abs(a) <= speed * ACCELERATION * 1.05).all(), np.abs(a).max(0) / ACCELERATION
    # kecepatan yang tertulis harus cocok dengan posisinya. Selisih terbesar yang wajar: percepatan berbalik di tengah selang
    dt = np.diff(t)[:, None]
    assert (np.abs(np.diff(q, axis=0) / dt - (v[1:] + v[:-1]) / 2) <= speed * ACCELERATION * dt / 4 + 0.01).all()
    return t[-1]


def compare(trajectory, actual):
    """Beda rencana dan gerak nyata setelah jeda waktu dihilangkan: joint [rad], ujung lengan [m]."""
    t, q, *_ = points(trajectory)
    seconds, real = actual
    def planned(shift):
        return np.stack([np.interp(seconds - shift, t, q[:, i]) for i in range(6)], 1)
    def cost(shift):
        return np.square(planned(shift) - real).sum()
    shift = min(np.arange(-0.2, seconds[-1], 0.05), key=cost)   # rekaman dimulai sebelum perencanaan selesai
    shift = min(np.arange(shift - 0.06, shift + 0.06, 0.001), key=cost)
    plan = planned(shift)
    tool = max(np.linalg.norm(fk(a)[0] - fk(b)[0]) for a, b in zip(plan[::10], real[::10]))
    return np.abs(plan - real).max(), tool


@pytest.fixture(scope="module")
def robot(tmp_path_factory):
    r = Planner(67, tmp_path_factory.mktemp("sim") / "planning.log", "rviz:=false", "obstacle:=true")
    r.scene("table", "cube", "cylinder", "ground_plane", "post")
    yield r
    r.close()


@pytest.fixture
def front(robot):
    """Mulai dari target depan, tiang masih berdiri."""
    result = robot.to(FRONT)
    assert result.error_code.val == OK, error_name(result.error_code.val)
    return robot


def test_scene_matches_gazebo(robot):
    scene = robot.scene()
    for item in scene.world.collision_objects:
        if item.id in ("cube", "cylinder", "post"):
            p = item.pose.position
            assert np.abs(robot.object_position(item.id) - [p.x, p.y, p.z]).max() < 0.002, item.id
    padding = {p.link_name: p.padding for p in scene.link_padding}
    print("jarak aman", padding)
    assert padding["link_4"] == padding["left_finger"] == 0.005 and padding["base_link"] == 0
    assert robot.valid(UPRIGHT) and robot.valid(STANDBY)


def test_joint_space_motion_and_timing(robot):
    """Gerak ke target joint. Separuh kecepatan harus lebih lama, dan kedua lintasan mematuhi batasnya."""
    slow = robot.to_joints(STANDBY, 0.25, plan_only=True)
    assert slow.error_code.val == OK
    fast = robot.to_joints(STANDBY, 0.5)
    assert fast.error_code.val == OK, error_name(fast.error_code.val)
    times = check_limits(slow.planned_trajectory, 0.25), check_limits(fast.planned_trajectory, 0.5)
    print("durasi 25% dan 50%:", times, "jarak waktu titik", np.diff(points(fast.planned_trajectory)[0]).max())
    assert times[0] > 1.4 * times[1]
    assert np.abs(robot.actual()[1][-1] - STANDBY).max() < 0.005


def test_linear_motion(front):
    """Turun lurus 5 cm lalu kembali: ujung lengan tetap di garis dan arahnya tetap."""
    down = matrix(quaternion(0, 180, 0))
    for end in ([0.38, 0, 0.17], FRONT[0]):
        path = front.line(end, [0, 180, 0])
        assert path.error_code.val == OK and path.fraction > 0.999, path.fraction
        check_limits(path.solution, 0.5)
        code = front.request(front.executor_client, ExecuteTrajectory.Goal(trajectory=path.solution)).error_code.val
        assert code == OK, error_name(code)
        real = front.actual()[1]
        a, b = fk(real[0])[0], np.array(end)
        u = (b - a) / np.linalg.norm(b - a)
        side = max(np.linalg.norm(np.cross(fk(q)[0] - a, u)) for q in real[::10])
        tilt = max(pose_error(fk(q), (a, down))[1] for q in real[::10])
        final = np.linalg.norm(fk(real[-1])[0] - b)
        print(f"lurus: menyimpang {side * 1000:.2f} mm, miring {np.degrees(tilt):.2f} derajat, ujung {final * 1000:.2f} mm")
        assert side < 0.002 and tilt < 0.02 and final < 0.001


def test_linear_motion_stops_at_obstacle(robot):
    """Garis yang seluruhnya terjangkau tetapi menembus tiang. Tanpa pemeriksaan tabrakan harus 100%."""
    start = robot.to(([0.36, 0.15, 0.22], [0, 180, 45]))
    assert start.error_code.val == OK, error_name(start.error_code.val)
    request = linear_request([0.15, 0.36, 0.22], quaternion(0, 180, 45))
    checked = robot.call(request).fraction
    request.avoid_collisions = False
    free = robot.call(request).fraction
    print(f"garis menembus tiang: {checked * 100:.0f}%, tanpa pemeriksaan tabrakan {free * 100:.0f}%")
    assert free > 0.999 and checked < 0.9


@pytest.mark.parametrize("xyz,yaw", [([0, 0.388, 0.13], 90), ([0.06, 0.38, 0.13], 90), ([0.255, 0.255, 0.22], 45)],
                         ids=["kubus", "meja", "tiang"])
def test_targets_inside_objects_are_rejected(robot, xyz, yaw):
    """Terjangkau oleh lengan, ditolak hanya karena tabrakan."""
    pose = stamped(xyz, quaternion(0, 180, yaw))
    assert robot.ik(pose, collisions=False)[0] == OK
    assert robot.ik(pose)[0] != OK
    assert robot.to((xyz, [0, 180, yaw]), plan_only=True).error_code.val != OK


def test_planner_reliability(front):
    """Rencana melewati tiang berulang kali: selalu berhasil, tidak pernah bertabrakan."""
    times, lengths, hits, front.replans = [], [], 0, 0
    for _ in range(20):
        r = front.to(CUBE, plan_only=True)
        assert r.error_code.val == OK, error_name(r.error_code.val)
        lengths.append(check_limits(r.planned_trajectory, 0.5))
        times.append(r.planning_time)
        hits += front.collisions(dense(r.planned_trajectory, 0.03))
    print(f"20 rencana: waktu median {np.median(times):.2f} s, maks {max(times):.2f} s, "
          f"durasi gerak {min(lengths):.1f}-{max(lengths):.1f} s, titik bertabrakan {hits}, direncanakan ulang {front.replans}")
    assert hits == 0 and front.replans <= 5


def test_avoids_obstacle_in_gazebo(front):
    """Bolak-balik melewati tiang di Gazebo. Tiang berdiri bebas, jadi tersenggol sedikit pun akan terlihat."""
    before = front.object_position("post")
    for target in (CUBE, FRONT, CUBE, FRONT):
        start = front.record(0.01)[1][-1][front.column(ARM)]
        r = front.to(target)
        assert r.error_code.val == OK, error_name(r.error_code.val)
        actual = front.actual()
        raw = np.abs(front.lag).max()
        assert front.collisions(straight(start, points(r.planned_trajectory)[1][-1])) > 0, "gerak langsung tidak terhalang"
        assert front.collisions(dense(r.planned_trajectory)) == 0
        assert front.collisions(actual[1][::20]) == 0
        joint, tool = compare(r.planned_trajectory, actual)
        end = pose_error(fk(actual[1][-1]), (np.array(target[0]), matrix(quaternion(*target[1]))))
        print(f"rencana vs Gazebo: galat sesaat {raw:.4f} rad, bentuk {joint:.4f} rad / {tool * 1000:.2f} mm, "
              f"akhir {end[0] * 1000:.2f} mm")
        assert joint < 0.01 and tool < 0.005 and end[0] < 0.002
    assert np.abs(front.object_position("post") - before).max() < 0.0005


def test_direct_motion_hits_obstacle(front):
    """Pembanding, dijalankan terakhir: tanpa MoveIt, gerak joint langsung memang menjatuhkan tiang."""
    before = front.object_position("post")
    goal = points(front.to(CUBE, plan_only=True).planned_trajectory)[1][-1]
    start = front.record(0.01)[1][-1][front.column(ARM)]
    front.move(list(goal), 2 * duration(start, goal))
    assert np.abs(front.object_position("post") - before).max() > 0.02
