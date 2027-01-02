"""Uji pick-and-place dengan kontak fisik di Gazebo. Hasil selalu diperiksa dari posisi benda yang sebenarnya."""
import re
import subprocess

import numpy as np
import pytest
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene, GetStateValidity
from test_moveit import ARM, fk  # test_moveit juga menambahkan scripts/ ke sys.path
from test_planning import Planner
from move_to_pose import linear_request, quaternion
from pick_place import LIFT, PickPlace, TaskError

HOME, SPOT = (0.0, 0.388), (-0.10, 0.375)


@pytest.fixture(scope="module")
def robot(tmp_path_factory):
    r = Planner(68, tmp_path_factory.mktemp("sim") / "pick.log", "rviz:=false", "obstacle:=true")
    r.scene("table", "cube", "cylinder", "ground_plane", "post")
    yield r
    r.close()


@pytest.fixture(scope="module")
def task(robot):
    return PickPlace(robot.node, robot.executor)


def joints(robot):
    return robot.record(0.02)[1][-1][robot.column(ARM)]


def in_tool(robot, name):
    """Posisi benda dilihat dari tool0."""
    p, R = fk(joints(robot))
    return R.T @ (robot.object_position(name) - p)


def attached(robot):
    request = PlanningSceneComponents(components=PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
    return [a.object.id for a in robot.call(GetPlanningScene.Request(components=request)).scene.robot_state.attached_collision_objects]


def test_refuses_bad_targets(robot, task):
    """Tujuan di luar jangkauan atau di atas silinder ditolak sebelum lengan bergerak."""
    before = joints(robot)
    for target in ((0.0, 0.55), (0.13, 0.366)):
        with pytest.raises(TaskError, match="tujuan"):
            task.pick("cube", target)
    assert np.abs(joints(robot) - before).max() < 0.002


def test_grasp_holds(robot, task):
    """Kubus dijepit hanya oleh gesekan: tidak bergeser saat ditahan dan digoyang."""
    task.pick("cube", HOME)
    assert attached(robot) == ["cube"]
    assert robot.object_position("cube")[2] > 0.055 + 0.8 * LIFT
    start, q = in_tool(robot, "cube"), joints(robot)
    robot.record(5, timeout=90)
    hold = np.linalg.norm(in_tool(robot, "cube") - start)
    for change in ([-0.5, -0.3, 0, 0, 0, 0], [0] * 6, [0, -0.3, 0, 0, -0.4, 1.0], [0] * 6):
        assert robot.move(list(q + change)) == 0
    shake = np.linalg.norm(in_tool(robot, "cube") - start)
    print(f"geser: ditahan 5 s {hold * 1000:.2f} mm, setelah digoyang {shake * 1000:.2f} mm")
    assert hold < 0.001 and shake < 0.003


def test_held_cube_is_part_of_the_robot(robot, task):
    """MoveIt menghitung kubus yang dibawa: ada pose yang hanya menabrak karena kubusnya."""
    assert attached(robot) == ["cube"]
    request = linear_request([*HOME, task.held["z"] - 0.0025], quaternion(0, 180, 90))   # jari masih 5,5 mm di atas meja
    request.avoid_collisions = False
    low = robot.call(request).solution.joint_trajectory
    q = [low.points[-1].positions[low.joint_names.index(j)] for j in ARM]
    result = robot.call(GetStateValidity.Request(robot_state=robot.state(q), group_name="arm"))
    touching = {frozenset((c.contact_body_1, c.contact_body_2)) for c in result.contacts}
    print("bersentuhan:", touching)
    assert not result.valid and touching == {frozenset(("cube", "table"))}


def test_places_cube(robot, task):
    error = task.place(*SPOT)
    robot.record(0.5)
    p = robot.object_position("cube")
    print(f"galat letak {np.hypot(*(p[:2] - SPOT)) * 1000:.2f} mm")
    assert attached(robot) == []
    assert np.hypot(*(p[:2] - SPOT)) < 0.003 and abs(p[2] - 0.055) < 0.001 and error < 0.003


def test_missing_cube_is_reported(robot, task, monkeypatch):
    """Posisi yang dilaporkan salah: jari menutup di udara, dan tugas berhenti sebelum memindahkan."""
    real = task.object_pose

    def wrong(name):
        pose = real(name)
        if name == "cube":
            pose.position.x, pose.position.y = HOME
        return pose
    monkeypatch.setattr(task, "object_pose", wrong)
    with pytest.raises(TaskError, match="tidak terjepit"):
        task.pick("cube", SPOT)
    assert task.held is None and attached(robot) == []
    assert np.hypot(*(robot.object_position("cube")[:2] - SPOT)) < 0.003


@pytest.mark.parametrize("name,target,cycles", [("cube", HOME, 5), ("cylinder", (0.19, 0.338), 4)], ids=["kubus", "silinder"])
def test_repeated_transfers(robot, task, name, target, cycles):
    """Node dijalankan seperti oleh pengguna. Benda lain dan tiang tidak boleh tersentuh."""
    others = [n for n in ("cube", "cylinder", "post") if n != name]
    start, before = robot.object_position(name), {n: robot.object_position(n) for n in others}
    task.grip(0)
    run = subprocess.run(["ros2", "run", "moveo_moveit_config", "pick_place.py", name, *map(str, target), "--cycles", str(cycles)],
                         env=robot.env, capture_output=True, text=True, timeout=500)
    print(run.stdout, run.stderr)
    assert run.returncode == 0
    errors = [float(x) for x in re.findall(r"galat ([\d.]+) mm", run.stdout)]
    assert len(errors) == cycles and max(errors) < 5
    end = np.array(target) if cycles % 2 else start[:2]
    assert np.hypot(*(robot.object_position(name)[:2] - end)) < 0.005
    for n in others:
        assert np.abs(robot.object_position(n) - before[n]).max() < 0.001, n
