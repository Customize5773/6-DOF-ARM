"""Uji fisika Moveo di Gazebo tanpa GUI: diam, menahan beban, tabrakan, dan jatuh saat tidak dikontrol."""
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from control_msgs.action import FollowJointTrajectory

from sim import ARM, GRIPPER, PKG, STANDBY, UPRIGHT, Sim

HORIZONTAL = [0, 1.45, 0, 0, 0, 0]       # mendekati beban gravitasi J2 terbesar
INTO_BOARD = [0, 1.45, 1.28, 0, 0, 0]    # gripper menembus papan dasar bila tabrakan mati
INTO_TABLE = [1.9, 1.45, 1.0, 0, 0, 0]   # gripper menembus meja bila tabrakan mati


@pytest.fixture(scope="module")
def robot():
    return ET.fromstring(subprocess.run(["xacro", str(PKG / "urdf/moveo_gazebo.urdf.xacro")],
                                        check=True, capture_output=True, text=True).stdout)


@pytest.fixture(scope="module")
def sims(tmp_path_factory):
    """Dua simulasi berjalan bersamaan: dengan controller, dan tanpa controller dengan gravitasi miring 45°."""
    tmp = tmp_path_factory.mktemp("sim")
    world = (PKG / "worlds/moveo.sdf").read_text()
    assert "0 0 -9.81" in world
    # Pada pose tegak lengan seimbang karena gesekan, jadi gravitasi dimiringkan supaya pasti jatuh
    (tmp / "tilted.sdf").write_text(world.replace("0 0 -9.81", "6.94 0 -6.94"))
    both = [Sim(61, tmp / "held.log"), Sim(62, tmp / "limp.log", "control:=false", f"world:={tmp}/tilted.sdf")]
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
    """Kontrol negatif: tanpa controller lengan harus jatuh, berhenti, dan tidak melewati batas joint."""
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
    assert held.move(pose) == FollowJointTrajectory.Result.SUCCESSFUL
    held.record(0.5)
    _, q, v = held.record(1)
    col = held.column(ARM + GRIPPER)
    error, jitter = np.abs(q[:, col] - [*pose, *[0.0] * 6]).max(), np.ptp(q, axis=0).max()
    print(f"galat maks {error:.2e} rad, getaran puncak-ke-puncak {jitter:.2e} rad, kecepatan maks {np.abs(v).max():.2e}")
    assert error < 0.005
    assert jitter < 0.001


@pytest.mark.parametrize("pose", [INTO_BOARD, INTO_TABLE], ids=["papan", "meja"])
def test_collision_aborts_motion(held, pose):
    """Gerak yang menabrak harus dibatalkan controller, lengan diam, lalu bisa kembali."""
    assert held.move(UPRIGHT) == FollowJointTrajectory.Result.SUCCESSFUL
    assert held.move(pose) == FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
    held.record(1)
    _, q, v = held.record(1)
    print("berhenti di", q[-1][held.column(ARM)].round(3).tolist(), f"kecepatan maks {np.abs(v).max():.4f} rad/s")
    assert np.abs(v).max() < 0.05
    assert held.move(UPRIGHT) == FollowJointTrajectory.Result.SUCCESSFUL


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
