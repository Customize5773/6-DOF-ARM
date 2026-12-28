"""Uji fisika Moveo di Gazebo tanpa GUI: diam, menahan beban, tabrakan, dan jatuh saat tidak ditahan."""
import json
import os
import signal
import subprocess
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

PKG = Path(__file__).resolve().parent.parent
ARM = [f"joint_{i}" for i in range(1, 7)]
GRIPPER = ["gripper_joint", "left_gear_joint", "left_pivot_joint", "right_pivot_joint",
           "left_finger_joint", "right_finger_joint"]
UPRIGHT = [0.0] * 6
STANDBY = [0, 0.5236, 1.0472, 0, 1.0472, 0]
# Target sengaja di dalam batas joint: tepat di batas, constraint batas DART bentrok dengan servo dan lengan bergetar
HORIZONTAL = [0, 1.45, 0, 0, 0, 0]       # mendekati beban gravitasi J2 terbesar
INTO_BOARD = [0, 1.45, 1.28, 0, 0, 0]    # gripper menembus papan dasar bila tabrakan mati
INTO_TABLE = [1.9, 1.45, 1.0, 0, 0, 0]   # gripper menembus meja bila tabrakan mati


@pytest.fixture(scope="module")
def robot():
    return ET.fromstring(subprocess.run(["xacro", str(PKG / "urdf/moveo_gazebo.urdf.xacro")],
                                        check=True, capture_output=True, text=True).stdout)


class Sim:
    def __init__(self, domain, log, *args):
        self.env = {**os.environ, "ROS_DOMAIN_ID": str(domain), "GZ_PARTITION": f"moveo_test_{domain}"}
        self.log = open(log, "w")
        self.proc = subprocess.Popen(["ros2", "launch", "moveo_gazebo", "sim.launch.py", "gui:=false", *args],
                                     env=self.env, stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node("physics_test", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.samples = []
        self.node.create_subscription(JointState, "/joint_states", self.on_state, 100)
        self.pubs = {j: self.node.create_publisher(Float64, f"/moveo/{j}/cmd", 10) for j in ARM + ["gripper_joint"]}

    def on_state(self, msg):
        self.names = list(msg.name)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.samples.append((t, list(msg.position), list(msg.velocity)))

    def record(self, seconds, timeout=40):
        """Rekam selama `seconds` detik waktu simulasi. Hasil: t, posisi, kecepatan."""
        self.samples = []
        end = time.monotonic() + timeout
        while not self.samples or self.samples[-1][0] - self.samples[0][0] < seconds:
            assert time.monotonic() < end, f"/joint_states tidak cukup, lihat {self.log.name}"
            self.executor.spin_once(timeout_sec=0.1)
        t, q, v = (np.array(x) for x in zip(*self.samples))
        assert np.isfinite(q).all() and np.isfinite(v).all()
        return t, q, v

    def command(self, pose, gripper=0.0):
        end = time.monotonic() + 10
        while any(p.get_subscription_count() == 0 for p in self.pubs.values()):
            assert time.monotonic() < end, "bridge perintah tidak terhubung"
            time.sleep(0.05)
        for joint, value in zip(ARM + ["gripper_joint"], [*pose, gripper]):
            self.pubs[joint].publish(Float64(data=float(value)))

    def column(self, joints):
        return [self.names.index(j) for j in joints]

    def object_position(self, name):
        out = subprocess.run(["gz", "topic", "-e", "-n", "1", "--json-output", "-t", "/world/moveo/dynamic_pose/info"],
                             env=self.env, capture_output=True, text=True, timeout=10, check=True).stdout
        p = next(x for x in json.loads(out)["pose"] if x["name"] == name)["position"]
        return np.array([p.get(k, 0.0) for k in "xyz"])

    def close(self):
        os.killpg(self.proc.pid, signal.SIGINT)
        try:
            self.proc.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(self.proc.pid, signal.SIGKILL)
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)
        self.log.close()


@pytest.fixture(scope="module")
def sims(tmp_path_factory):
    """Dua simulasi berjalan bersamaan: ditahan, dan tanpa penahan dengan gravitasi miring 45°."""
    tmp = tmp_path_factory.mktemp("sim")
    world = (PKG / "worlds/moveo.sdf").read_text()
    assert "0 0 -9.81" in world
    # Pada pose tegak lengan seimbang karena gesekan, jadi gravitasi dimiringkan supaya pasti jatuh
    (tmp / "tilted.sdf").write_text(world.replace("0 0 -9.81", "6.94 0 -6.94"))
    both = [Sim(61, tmp / "held.log"), Sim(62, tmp / "limp.log", "hold:=false", f"world:={tmp}/tilted.sdf")]
    yield both
    for s in both:
        s.close()


@pytest.fixture
def held(sims):
    return sims[0]


def test_holding_torque_covers_gravity(robot):
    """Torsi gravitasi statis pada pose terburuk (lengan mendatar) harus di bawah separuh effort."""
    joints = {j.get("name"): j for j in robot.findall("joint")}
    offset = {n: np.array(j.find("origin").get("xyz").split(), float) if j.find("origin") is not None else np.zeros(3)
              for n, j in joints.items()}
    children = {}
    for j in joints.values():
        children.setdefault(j.find("parent").get("link"), []).append(j)
    inertial = {l.get("name"): l.find("inertial") for l in robot.findall("link")}

    def moment(link):  # massa dan sum(m·z) terhadap asal link, lengan lurus
        i = inertial[link]
        m = float(i.find("mass").get("value")) if i is not None else 0.0
        mz = m * float(i.find("origin").get("xyz").split()[2]) if i is not None else 0.0
        for j in children.get(link, []):
            mc, mzc = moment(j.find("child").get("link"))
            m, mz = m + mc, mz + mzc + mc * offset[j.get("name")][2]
        return m, mz

    for name in ("joint_2", "joint_3", "joint_5"):
        torque = 9.81 * moment(joints[name].find("child").get("link"))[1]
        effort = float(joints[name].find("limit").get("effort"))
        print(f"{name}: gravitasi {torque:.2f} N·m, effort {effort} N·m")
        assert 0 < torque < effort / 2


def test_gazebo_loads_correct_masses(robot, tmp_path):
    """SDF hasil konversi: massa total tetap, gripper_base menyatu ke link_6, semua inersia valid."""
    (tmp_path / "m.urdf").write_text(ET.tostring(robot, encoding="unicode"))
    out = subprocess.run(["gz", "sdf", "-p", str(tmp_path / "m.urdf")], check=True, capture_output=True, text=True)
    urdf = {l.get("name"): float(l.find("inertial/mass").get("value"))
            for l in robot.findall("link") if l.find("inertial") is not None}
    sdf = {l.get("name"): l.find("inertial") for l in ET.fromstring(out.stdout).iter("link")}
    mass = {n: float(i.find("mass").text) for n, i in sdf.items()}
    print(f"massa total {sum(mass.values()):.4f} kg, link_6 {mass['link_6']:.4f} kg")
    assert set(mass) == set(urdf) - {"gripper_base"}
    assert sum(mass.values()) == pytest.approx(sum(urdf.values()), abs=1e-6)
    assert mass["link_6"] == pytest.approx(urdf["link_6"] + urdf["gripper_base"], abs=1e-6)
    for name, inertial in sdf.items():
        ixx, ixy, ixz, iyy, iyz, izz = (float(inertial.find(f"inertia/{k}").text)
                                        for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"))
        a, b, c = np.linalg.eigvalsh([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])
        assert a > 0 and a + b >= c * 0.999, name


def test_limp_arm_falls_and_stays_in_limits(sims, robot):
    """Kontrol negatif: tanpa penahan lengan harus jatuh, berhenti, dan tidak melewati batas joint."""
    limp = sims[1]
    limp.record(5)
    _, q, v = limp.record(1)
    print(dict(zip(limp.names, q[-1].round(3))))
    assert abs(q[-1][limp.column(["joint_2"])[0]]) > 1.0
    assert np.abs(v[:, limp.column(ARM)]).max() < 0.05
    for joint in robot.findall("joint"):
        limit = joint.find("limit")
        if limit is not None:
            x = q[:, limp.column([joint.get("name")])]
            assert x.min() > float(limit.get("lower")) - 0.02 and x.max() < float(limit.get("upper")) + 0.02


@pytest.mark.parametrize("pose", [UPRIGHT, STANDBY, HORIZONTAL], ids=["tegak", "siaga", "mendatar"])
def test_holds_still(held, pose):
    held.command(pose)
    held.record(2.5)
    _, q, v = held.record(1)
    target = np.array([*pose, *[0.0] * 6])
    col = held.column(ARM + GRIPPER)
    error, jitter = np.abs(q[:, col] - target).max(), np.ptp(q, axis=0).max()
    print(f"galat maks {error:.2e} rad, getaran puncak-ke-puncak {jitter:.2e} rad, kecepatan maks {np.abs(v).max():.2e}")
    assert error < 0.005
    assert jitter < 0.001


def test_gripper_joints_move_together(held):
    for target in (1.0, 0.0, 1.0, 0.0):
        held.command(UPRIGHT, gripper=target)
        held.record(1)
        _, q, _ = held.record(0.2)
        assert np.abs(q[:, held.column(GRIPPER)] - target).max() < 0.005


@pytest.mark.parametrize("pose", [INTO_BOARD, INTO_TABLE], ids=["papan", "meja"])
def test_collision_blocks_arm(held, pose):
    held.command(UPRIGHT)
    held.record(2.5)
    held.command(pose)
    held.record(2.5)
    _, q, v = held.record(1)
    short = np.abs(q[-1][held.column(ARM)] - pose).max()
    print("pose akhir", q[-1][held.column(ARM)].round(4).tolist())
    print(f"kurang {short:.3f} rad dari target, kecepatan maks {np.abs(v).max():.3f} rad/s")
    assert short > 0.02, "lengan mencapai target, berarti menembus"
    assert np.abs(v).max() < 0.05
    held.command(UPRIGHT)
    held.record(2.5)
    _, q, _ = held.record(0.5)
    assert np.abs(q).max() < 0.005


def test_objects_rest_on_table(held):
    """Dijalankan terakhir: benda tidak bergeser atau tenggelam sepanjang semua uji di atas."""
    for name, start in {"cube": (0, 0.388, 0.055), "cylinder": (0.13, 0.366, 0.065)}.items():
        error = np.abs(held.object_position(name) - start).max()
        print(f"{name}: bergeser {error * 1000:.3f} mm")
        assert error < 0.001


def test_real_time_factor(held):
    start = time.monotonic()
    t, _, _ = held.record(3)
    rtf = (t[-1] - t[0]) / (time.monotonic() - start)
    print(f"real-time factor {rtf:.2f}")
    assert rtf > 0.8
