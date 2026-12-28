"""Uji ros2_control di Gazebo: controller, trajectory, umpan balik, batas perintah, dan gripper."""
import numpy as np
import pytest
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.srv import ListControllers

from sim import ARM, GRIPPER, JOINTS, STANDBY, UPRIGHT, Sim

OK = FollowJointTrajectory.Result.SUCCESSFUL


@pytest.fixture(scope="module")
def sim(tmp_path_factory):
    s = Sim(63, tmp_path_factory.mktemp("sim") / "control.log")
    yield s
    s.close()


def test_controllers_active(sim):
    assert sim.arm.wait_for_server(40) and sim.gripper.wait_for_server(10)
    client = sim.node.create_client(ListControllers, "/controller_manager/list_controllers")
    assert client.wait_for_service(10)
    state = {c.name: c.state for c in sim.wait(client.call_async(ListControllers.Request())).controller}
    assert state == {n: "active" for n in ("joint_state_broadcaster", "arm_controller", "gripper_controller")}
    sim.record(0.1)
    assert set(ARM + GRIPPER) == set(sim.names)


@pytest.mark.parametrize("pose", [[1.2, 0.8, 0.9, 1.5, -0.8, 1.0], [-1.2, -0.7, -0.6, -1.5, 0.8, -1.0], STANDBY],
                         ids=["kanan", "kiri", "siaga"])
def test_all_six_joints_follow_trajectory(sim, pose):
    """Gerak besar pada batas kecepatan/percepatan: sampai, tidak melewati target, tidak ngebut."""
    _, q, _ = sim.record(0.05)
    start = q[-1][sim.column(ARM)]
    assert sim.move(pose) == OK
    sim.executor.spin_once(timeout_sec=0.1)
    _, q, v = sim.data()
    q, v = q[:, sim.column(ARM)], v[:, sim.column(ARM)]
    overshoot = ((q - pose) * np.sign(np.array(pose) - start)).max(axis=0)
    print(f"galat akhir {np.abs(q[-1] - pose).max():.2e} rad, lewat target {overshoot.max():.2e} rad")
    assert np.abs(q[-1] - pose).max() < 0.005
    assert overshoot.max() < 0.005
    assert (np.abs(v).max(axis=0) < [JOINTS[j]["velocity"] for j in ARM]).all()


def test_tracks_multi_waypoint_trajectory(sim):
    """Banyak titik tanpa berhenti, seperti keluaran MoveIt: sinus serempak dengan puncak 90% batas kecepatan."""
    centre, amp = np.array([0, 0.3, 0.3, 0, 0, 0]), np.array([1.0, 0.6, 0.6, 1.2, 0.9, 1.2])
    speed, accel = (np.array([JOINTS[j][k] for j in ARM]) for k in ("velocity", "acceleration"))
    w = min((0.9 * speed / amp).min(), np.sqrt(accel / amp).min())
    assert sim.move(centre - amp) == OK
    t = np.linspace(0, 2 * np.pi / w, 25)[1:]
    assert sim.follow([(centre - amp * np.cos(w * x), amp * w * np.sin(w * x), x) for x in t]) == OK
    lag = np.abs(sim.lag).max(axis=0)
    # Lengan tertinggal sekitar 20 ms (gain plugin 0.1 x 500 Hz). Selama sama untuk semua joint, bentuk lintasan terjaga:
    # setelah fase disamakan lewat J1, joint lain harus berada di tempat yang benar.
    _, q, v = sim.data()
    q, v = q[:, sim.column(ARM)], v[:, sim.column(ARM)]
    phase = -(q[:, :1] - centre[0]) / amp[0]
    path = np.abs(q - (centre - amp * phase)).max(axis=0)
    print(f"durasi {t[-1]:.1f} s, galat waktu puncak {lag.round(4)} rad ({1000 * (lag / (amp * w)).max():.0f} ms), "
          f"galat bentuk lintasan {path.round(4)} rad")
    assert len(sim.lag) > 50 and lag.max() < 0.045
    assert path.max() < 0.01
    assert (np.abs(v).max(axis=0) < speed).all()


def test_effort_feedback_matches_gravity(sim):
    """Lengan mendatar: effort J2 harus sama dengan torsi gravitasi hitungan MATLAB (7,38 N·m)."""
    assert sim.move([0, 1.45, 0, 0, 0, 0]) == OK
    sim.record(0.5)
    effort = sim.samples[-1][3][sim.column(["joint_2"])[0]]
    print(f"effort J2 {effort:.2f} N·m")
    assert abs(effort) == pytest.approx(7.38 * np.sin(1.45), rel=0.03)
    assert sim.move(UPRIGHT) == OK


def test_position_limit(sim):
    """Target di luar batas dipotong sebelum mencapai batas URDF, dan goal dilaporkan gagal."""
    assert sim.move([3.0, 0, 0, 0, 0, 0], 3.0) != OK
    _, q, _ = sim.data()
    peak = q[:, sim.column(["joint_1"])[0]].max()
    print(f"J1 maksimum {peak:.3f} rad, batas URDF {JOINTS['joint_1']['upper']}")
    assert peak < JOINTS["joint_1"]["upper"] - 0.01
    assert sim.move(UPRIGHT) == OK


def test_velocity_limit(sim):
    """Trajectory yang terlalu cepat: J3 tidak boleh melewati batas kecepatannya, dan goal gagal."""
    assert sim.move([0, 0, 1.0, 0, 0, 0], 0.3) != OK
    _, _, v = sim.data()
    peak = np.abs(v[:, sim.column(["joint_3"])[0]]).max()
    print(f"J3 maksimum {peak:.3f} rad/s, batas perintah {0.95 * JOINTS['joint_3']['velocity']:.3f}")
    assert peak < 0.96 * JOINTS["joint_3"]["velocity"]
    assert sim.move(UPRIGHT) == OK


@pytest.mark.parametrize("angle", [1.2, 0.5, 1.5, 0.0])
def test_gripper(sim, angle):
    assert sim.grip(angle).reached_goal
    _, q, _ = sim.record(0.3)
    q = q[-1][sim.column(GRIPPER)]
    print("bukaan", round(80 * np.cos(q[0]), 1), "mm, galat mimic", f"{np.ptp(q):.1e}")
    assert np.abs(q - angle).max() < 0.01


@pytest.mark.parametrize("geared", ["true", "false"])
def test_effort_limit_joint_4(geared, tmp_path):
    """Gerak yang sama ke pose J4 terberat: 2,0 N·m sampai, motor asli 0,216 N·m tidak kuat."""
    s = Sim(65, tmp_path / "j4.log", f"j4_geared:={geared}")
    try:
        assert s.move([0.7, -0.76, -0.81, 0, -1.19, 2.47]) == OK
        code = s.move([0.7, -0.76, -0.81, 1.78, -1.19, 2.47])
        _, q, _ = s.record(0.3)
        print(f"kode {code}, J4 berhenti di {q[-1][s.column(['joint_4'])[0]]:.2f} rad")
        assert (code == OK) == (geared == "true")
    finally:
        s.close()
