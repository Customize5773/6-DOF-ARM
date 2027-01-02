"""Menjalankan simulasi tanpa GUI untuk uji: merekam /joint_states dan mengirim goal ke controller."""
import json
import os
import signal
import subprocess
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from control_msgs.action import FollowJointTrajectory, ParallelGripperCommand
from control_msgs.msg import JointTrajectoryControllerState
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

PKG = Path(__file__).resolve().parent.parent
JOINTS = yaml.safe_load((Path(get_package_share_directory("moveo_description")) / "config/joints.yaml").read_text())
ARM = [f"joint_{i}" for i in range(1, 7)]
GRIPPER = ["gripper_joint", "left_gear_joint", "left_pivot_joint", "right_pivot_joint",
           "left_finger_joint", "right_finger_joint"]
UPRIGHT = [0.0] * 6
STANDBY = [0, 0.5236, 1.0472, 0, 1.0472, 0]


def duration(start, end):
    """Durasi gerak kubik diam-ke-diam pada 90% batas kecepatan dan batas percepatan."""
    d = np.abs(np.array(start) - end)
    v, a = (np.array([JOINTS[j][k] for j in ARM]) for k in ("velocity", "acceleration"))
    return max((1.5 * d / (0.9 * v)).max(), np.sqrt(6 * d / a).max(), 0.2)


class Sim:
    def __init__(self, domain, log, *args, launch=("moveo_gazebo", "sim.launch.py")):
        self.env = {**os.environ, "ROS_DOMAIN_ID": str(domain), "GZ_PARTITION": f"moveo_test_{domain}"}
        self.log = open(log, "w")
        self.proc = subprocess.Popen(["ros2", "launch", *launch, "gui:=false", *args],
                                     env=self.env, stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node(f"sim_test_{domain}", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.samples = []
        self.node.create_subscription(JointState, "/joint_states", self.on_state, 100)
        self.lag = []  # galat posisi J1-J6 terhadap trajectory
        self.node.create_subscription(JointTrajectoryControllerState, "/arm_controller/controller_state",
                                      lambda m: self.lag.append(m.error.positions), 100)
        self.arm = ActionClient(self.node, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.gripper = ActionClient(self.node, ParallelGripperCommand, "/gripper_controller/gripper_cmd")

    def on_state(self, msg):
        self.names = list(msg.name)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.samples.append((t, list(msg.position), list(msg.velocity), list(msg.effort)))

    def data(self):
        """Rekaman sejak record/goal terakhir: t, posisi, kecepatan."""
        t, q, v, _ = (np.array(x) for x in zip(*self.samples))
        assert np.isfinite(q).all() and np.isfinite(v).all()
        return t, q, v

    def record(self, seconds, timeout=40):
        """Rekam selama `seconds` detik waktu simulasi."""
        self.samples = []
        end = time.monotonic() + timeout
        while not self.samples or self.samples[-1][0] - self.samples[0][0] < seconds:
            assert time.monotonic() < end, f"/joint_states tidak cukup, lihat {self.log.name}"
            self.executor.spin_once(timeout_sec=0.1)
        return self.data()

    def wait(self, future, timeout=60):
        self.executor.spin_until_future_complete(future, timeout)
        assert future.done(), f"tidak ada jawaban, lihat {self.log.name}"
        return future.result()

    def send(self, client, goal):
        assert client.wait_for_server(30), f"controller tidak aktif, lihat {self.log.name}"
        self.record(0.01)
        handle = self.wait(client.send_goal_async(goal))
        assert handle.accepted
        return self.wait(handle.get_result_async()).result

    def move(self, pose, seconds=None):
        """Gerak ke satu pose, diam di akhir. Durasi bawaan mengikuti batas joint. Hasil: error_code."""
        _, q, _ = self.record(0.01)
        return self.follow([(pose, [0.0] * 6, seconds or duration(q[-1][self.column(ARM)], pose))])

    def follow(self, points):
        """points: (posisi, kecepatan, detik sejak mulai)."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ARM
        goal.trajectory.points = [
            JointTrajectoryPoint(positions=[float(x) for x in p], velocities=[float(x) for x in v],
                                 time_from_start=Duration(seconds=float(t)).to_msg()) for p, v, t in points]
        self.lag = []
        return self.send(self.arm, goal).error_code

    def grip(self, angle):
        goal = ParallelGripperCommand.Goal()
        goal.command.name = ["gripper_joint"]
        goal.command.position = [float(angle)]
        return self.send(self.gripper, goal)

    def column(self, joints):
        return [self.names.index(j) for j in joints]

    def object_position(self, name):
        out = subprocess.run(["gz", "topic", "-e", "-n", "1", "--json-output", "-t", "/world/moveo/dynamic_pose/info"],
                             env=self.env, capture_output=True, text=True, timeout=10, check=True).stdout
        p = next(x for x in json.loads(out.splitlines()[0])["pose"] if x["name"] == name)["position"]
        return np.array([p.get(k, 0.0) for k in "xyz"])

    def close(self):
        os.killpg(self.proc.pid, signal.SIGINT)
        try:
            self.proc.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(self.proc.pid, signal.SIGKILL)
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)
        self.log.close()
