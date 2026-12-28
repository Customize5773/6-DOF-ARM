"""Uji URDF hasil Xacro: struktur, FK terhadap data CAD, inersia, dan gripper."""
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

PKG = Path(__file__).resolve().parent.parent
ARM = [f"joint_{i}" for i in range(1, 7)]


def vec(el, key, default="0 0 0"):
    return np.array((el.get(key, default) if el is not None else default).split(), float)


def make_urdf(*args):
    return subprocess.run(["xacro", str(PKG / "urdf/moveo.urdf.xacro"), *args],
                          check=True, capture_output=True, text=True).stdout


@pytest.fixture(scope="module")
def robot():
    return ET.fromstring(make_urdf())


def fk(robot, link, **q):
    """Transformasi base_link -> link (semua rpy di model ini nol)."""
    by_child = {j.find("child").get("link"): j for j in robot.findall("joint")}
    T = np.eye(4)
    while link != "base_link":
        j = by_child[link]
        assert not vec(j.find("origin"), "rpy").any()
        A = np.eye(4)
        A[:3, 3] = vec(j.find("origin"), "xyz")
        if j.get("type") == "revolute":
            m = j.find("mimic")
            a = q.get(m.get("joint") if m is not None else j.get("name"), 0.0)
            x, y, z = vec(j.find("axis"), "xyz")
            K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
            A[:3, :3] = np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K
        T = A @ T
        link = j.find("parent").get("link")
    return T


def test_check_urdf(tmp_path):
    f = tmp_path / "moveo.urdf"
    f.write_text(make_urdf())
    out = subprocess.run(["check_urdf", str(f)], capture_output=True, text=True)
    assert out.returncode == 0, out.stdout + out.stderr


def test_independent_joints(robot):
    moving = [j for j in robot.findall("joint") if j.get("type") != "fixed"]
    independent = [j.get("name") for j in moving if j.find("mimic") is None]
    assert sorted(independent) == sorted(ARM + ["gripper_joint"])
    assert len(moving) - len(independent) == 5


def test_zero_pose_is_upright(robot):
    T = fk(robot, "tool0")
    assert np.allclose(T[:3, :3], np.eye(3))
    assert np.allclose(T[:3, 3], [0, 0, 0.2315 + 0.22112 + 0.2230 + 0.041 + 0.045])


def test_fk_matches_cad_pose(robot):
    """Sudut dan titik dari assembly SolidWorks (docs/phase01_verify.py), J1 = 0, tanpa offset lateral."""
    q = dict(zip(ARM[1:5], np.radians([42.488, 26.782, 8.171, 52.768])))
    assert np.allclose(fk(robot, "link_3", **q)[:3, 3], [0.149357, 0, 0.394559], atol=1e-5)
    assert np.allclose(fk(robot, "link_5", **q)[:3, 3], [0.357920, 0, 0.473492], atol=1e-5)


def test_wrist_is_spherical(robot):
    """Memutar J4, J5, J6 tidak boleh memindahkan wrist center."""
    q = dict(joint_2=0.4, joint_3=0.7)
    a = fk(robot, "link_5", **q)[:3, 3]
    b = fk(robot, "link_5", **q, joint_4=1.1, joint_5=-0.8, joint_6=2.0)
    assert np.allclose(a, b[:3, 3])
    axis6 = fk(robot, "link_6", **q, joint_4=1.1, joint_5=-0.8)
    d = axis6[:3, 3] - a
    assert np.allclose(np.cross(d, axis6[:3, 2]), 0, atol=1e-9)


def test_positive_pitch_leans_forward(robot):
    for j in ("joint_2", "joint_3", "joint_5"):
        assert fk(robot, "tool0", **{j: 0.3})[0, 3] > 0.01


@pytest.mark.parametrize("g", [0.0, 0.7, 1.53])
def test_gripper_is_parallel(robot, g):
    left, right = (fk(robot, f"{s}_finger", gripper_joint=g) for s in ("left", "right"))
    assert np.allclose(left[:3, :3], np.eye(3)) and np.allclose(right[:3, :3], np.eye(3))
    # poros jari 14 mm di luar permukaan jepit, jadi bukaan = jarak poros - 28 mm
    assert np.isclose(left[1, 3] - right[1, 3] - 0.028, 0.080 * np.cos(g))


def test_inertia_and_meshes(robot):
    for link in robot.findall("link"):
        for mesh in link.iter("mesh"):
            f = PKG / mesh.get("filename").removeprefix("package://moveo_description/")
            assert f.stat().st_size > 84, f
        if link.get("name") in ("world", "tool0"):
            continue
        assert float(link.find("inertial/mass").get("value")) > 0
        i = {k: float(v) for k, v in link.find("inertial/inertia").attrib.items()}
        ev = np.linalg.eigvalsh([[i["ixx"], i["ixy"], i["ixz"]],
                                 [i["ixy"], i["iyy"], i["iyz"]],
                                 [i["ixz"], i["iyz"], i["izz"]]])
        assert ev[0] > 0 and ev[0] + ev[1] >= ev[2] * 0.999, link.get("name")


def test_j4_motor_option(robot):
    def effort(r):
        return float(r.find("joint[@name='joint_4']/limit").get("effort"))
    assert effort(robot) == 2.0
    assert effort(ET.fromstring(make_urdf("j4_geared:=false"))) == 0.216
