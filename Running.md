```bash
cd ~/6-DOF-ARM
docker/moveo.sh display
```

```bash
cd ~/6-DOF-ARM
docker/moveo.sh build
docker/moveo.sh sim
git push
```

# Lengan ke pose siaga dalam 3 detik
```bash
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6], points: [{positions: [0, 0.52, 1.05, 0, 1.05, 0], velocities: [0, 0, 0, 0, 0, 0], time_from_start: {sec: 3}}]}}"
```

# Gripper menutup sampai bukaan 30 mm (0 = terbuka 80 mm)
```bash
ros2 action send_goal /gripper_controller/gripper_cmd control_msgs/action/ParallelGripperCommand \
  "{command: {name: [gripper_joint], position: [1.19]}}"
```