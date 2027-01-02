# Graph Report - 6-DOF-ARM  (2027-01-02)

## Corpus Check
- 36 files · ~26,177 words
- Verdict: corpus is large enough that graph structure adds value.
- Unclassified: 57 file(s) not represented in the graph (top: .stl 35, .xacro 6, (none) 5)

## Summary
- 694 nodes · 1118 edges · 51 communities (43 shown, 8 thin omitted)
- Extraction: 92% EXTRACTED · 8% INFERRED · 0% AMBIGUOUS · INFERRED: 86 edges (avg confidence: 0.86)
- Token cost: 0 input · 0 output

## Graph Freshness
- Built from commit: `d7bd7637`
- Run `git rev-parse HEAD` and compare to check if the graph is stale.
- Run `graphify update .` after code changes (no API cost).

## Community Hubs (Navigation)
- test_moveit.py
- left_finger
- joint_4
- Sim
- README.md
- moveit.launch.py
- ros__parameters
- PickPlace
- sim.py
- Analisis MATLAB: Kinematika, Torsi, dan Percepatan
- numpy
- phase01_verify.py
- test_pick_place.py
- arm_controller
- ompl_planning.yaml
- PHASE 01: Analisis Mekanik dan Desain 6-DOF
- test_description.py
- numpy
- joint_2
- joint_3
- joint_5
- base_link
- gripper_base
- left_gear
- left_pivot
- link_1
- link_2
- link_3
- link_6
- right_finger
- arm
- PHASE 07: gripper dan pick-and-place
- Running.md
- AGENTS.md
- moveo.sh
- joint_1
- joint_6
- PHASE 02: URDF/Xacro
- link_4
- link_5
- right_gear
- right_pivot
- PHASE 03: World dan Fisika Gazebo
- PHASE 05: kinematika dan MoveIt 2
- PHASE 06: perencanaan gerak dan penghindaran tabrakan
- gripper_joint
- PHASE 04: ros2_control
- joints.yaml

## God Nodes (most connected - your core abstractions)
1. `PickPlace` - 24 edges
2. `Sim` - 22 edges
3. `quaternion()` - 21 edges
4. `TaskError` - 17 edges
5. `fk()` - 14 edges
6. `MoveIt` - 13 edges
7. `Planner` - 13 edges
8. `error_name()` - 12 edges
9. `joint_4` - 11 edges
10. `test_avoids_obstacle_in_gazebo()` - 11 edges

## Surprising Connections (you probably didn't know these)
- `Yang perlu diingat` --references--> `effort()`  [INFERRED]
  docs/phase04_ros2_control.md → moveo_ros2_ws/src/moveo_description/test/test_description.py
- `9. Risiko dan acceptance criteria` --references--> `moveit()`  [INFERRED]
  docs/phase01_analisis_mekanik.md → moveo_ros2_ws/src/moveo_moveit_config/test/test_moveit.py
- `7. Model dibandingkan dengan Gazebo` --references--> `effort()`  [INFERRED]
  docs/analisis_matlab.md → moveo_ros2_ws/src/moveo_description/test/test_description.py
- `test_direct_motion_hits_obstacle()` --calls--> `duration()`  [INFERRED]
  moveo_ros2_ws/src/moveo_moveit_config/test/test_planning.py → moveo_ros2_ws/src/moveo_gazebo/test/sim.py
- `sims()` --uses--> `Sim`  [INFERRED]
  moveo_ros2_ws/src/moveo_gazebo/test/test_physics.py → moveo_ros2_ws/src/moveo_gazebo/test/sim.py

## Import Cycles
- None detected.

## Communities (51 total, 8 thin omitted)

### Community 0 - "test_moveit.py"
Cohesion: 0.07
Nodes (25): main(), objects(), error_name(), linear_request(), main(), pose_goal(), quaternion(), should_replan() (+17 more)

### Community 1 - "left_finger"
Cohesion: 0.22
Nodes (9): left_finger, ixx, ixy, ixz, iyy, iyz, izz, mass (+1 more)

### Community 2 - "joint_4"
Cohesion: 0.18
Nodes (11): joint_4, acceleration, axis, damping, effort, effort_ungeared, friction, lower (+3 more)

### Community 3 - "Sim"
Cohesion: 0.10
Nodes (10): Sim, sim(), test_all_six_joints_follow_trajectory(), test_controllers_active(), test_effort_feedback_matches_gravity(), test_effort_limit_joint_4(), test_gripper(), test_position_limit() (+2 more)

### Community 5 - "moveit.launch.py"
Cohesion: 0.13
Nodes (4): generate_launch_description(), joint_limits(), load(), nodes()

### Community 6 - "ros__parameters"
Cohesion: 0.05
Nodes (43): arm_controller, ros__parameters, type, goal_time, joint_1, joint_2, joint_3, joint_4 (+35 more)

### Community 7 - "PickPlace"
Cohesion: 0.14
Nodes (4): PickPlace, attempt(), attempt(), TaskError

### Community 8 - "sim.py"
Cohesion: 0.07
Nodes (11): duration(), held(), robot(), sims(), test_collision_aborts_motion(), test_holding_torque_covers_gravity(), moment(), test_holds_still() (+3 more)

### Community 9 - "Analisis MATLAB: Kinematika, Torsi, dan Percepatan"
Cohesion: 0.22
Nodes (9): 1. Pose dan ruang kerja, 2. Torsi gravitasi dan payload, 3. Singularitas, 4. J4 tanpa gearbox, 5. Batas percepatan, 6. Gripper, Analisis MATLAB: Kinematika, Torsi, dan Percepatan, Cara hitungan diperiksa (+1 more)

### Community 10 - "numpy"
Cohesion: 0.07
Nodes (24): build(), hits(), hull(), inertial(), poses(), sweep(), exact_ik(), fk() (+16 more)

### Community 11 - "phase01_verify.py"
Cohesion: 0.15
Nodes (6): component_poses(), walk(), fk(), relation(), rot(), tooth_count()

### Community 12 - "test_pick_place.py"
Cohesion: 0.12
Nodes (11): attached(), in_tool(), joints(), robot(), task(), test_grasp_holds(), test_held_cube_is_part_of_the_robot(), test_missing_cube_is_reported() (+3 more)

### Community 13 - "arm_controller"
Cohesion: 0.14
Nodes (13): action_ns, default, joints, type, action_ns, default, joints, type (+5 more)

### Community 14 - "ompl_planning.yaml"
Cohesion: 0.12
Nodes (16): arm, default_planner_config, longest_valid_segment_fraction, planner_configs, gripper, default_planner_config, planner_configs, planner_configs (+8 more)

### Community 15 - "PHASE 01: Analisis Mekanik dan Desain 6-DOF"
Cohesion: 0.13
Nodes (15): 1. Ringkasan, 2. Audit repositori, 3. Struktur link dan joint asli, 4. Geometri terukur, 5. Gripper, 6. Opsi joint keenam, 7. Rantai kinematika target, 8. Parameter yang belum lengkap (+7 more)

### Community 16 - "test_description.py"
Cohesion: 0.24
Nodes (7): 7. Model dibandingkan dengan Gazebo, make_urdf(), robot(), test_check_urdf(), test_j4_motor_option(), effort(), test_gazebo_loads_correct_masses()

### Community 17 - "numpy"
Cohesion: 0.19
Nodes (7): fk(), test_fk_matches_cad_pose(), test_gripper_is_parallel(), test_positive_pitch_leans_forward(), test_wrist_is_spherical(), test_zero_pose_is_upright(), vec()

### Community 18 - "joint_2"
Cohesion: 0.20
Nodes (10): joint_2, acceleration, axis, damping, effort, friction, lower, upper (+2 more)

### Community 19 - "joint_3"
Cohesion: 0.20
Nodes (10): joint_3, acceleration, axis, damping, effort, friction, lower, upper (+2 more)

### Community 20 - "joint_5"
Cohesion: 0.20
Nodes (10): joint_5, acceleration, axis, damping, effort, friction, lower, upper (+2 more)

### Community 21 - "base_link"
Cohesion: 0.22
Nodes (9): base_link, ixx, ixy, ixz, iyy, iyz, izz, mass (+1 more)

### Community 22 - "gripper_base"
Cohesion: 0.22
Nodes (9): gripper_base, ixx, ixy, ixz, iyy, iyz, izz, mass (+1 more)

### Community 23 - "left_gear"
Cohesion: 0.22
Nodes (9): left_gear, ixx, ixy, ixz, iyy, iyz, izz, mass (+1 more)

### Community 24 - "left_pivot"
Cohesion: 0.22
Nodes (9): left_pivot, ixx, ixy, ixz, iyy, iyz, izz, mass (+1 more)

### Community 25 - "link_1"
Cohesion: 0.22
Nodes (9): link_1, ixx, ixy, ixz, iyy, iyz, izz, mass (+1 more)

### Community 26 - "link_2"
Cohesion: 0.22
Nodes (9): link_2, ixx, ixy, ixz, iyy, iyz, izz, mass (+1 more)

### Community 27 - "link_3"
Cohesion: 0.22
Nodes (9): link_3, ixx, ixy, ixz, iyy, iyz, izz, mass (+1 more)

### Community 28 - "link_6"
Cohesion: 0.22
Nodes (9): link_6, ixx, ixy, ixz, iyy, iyz, izz, mass (+1 more)

### Community 29 - "right_finger"
Cohesion: 0.22
Nodes (9): right_finger, ixx, ixy, ixz, iyy, iyz, izz, mass (+1 more)

### Community 30 - "arm"
Cohesion: 0.40
Nodes (4): arm, kinematics_solver, kinematics_solver_timeout, solve_type

### Community 31 - "PHASE 07: gripper dan pick-and-place"
Cohesion: 0.25
Nodes (8): Gaya jepit, Hasil uji, Masalah yang ditemukan dan diperbaiki, Menjalankan, PHASE 07: gripper dan pick-and-place, Urutan kerja, Yang ditambahkan, Yang perlu diingat

### Community 36 - "joint_1"
Cohesion: 0.20
Nodes (10): joint_1, acceleration, axis, damping, effort, friction, lower, upper (+2 more)

### Community 37 - "joint_6"
Cohesion: 0.20
Nodes (10): joint_6, acceleration, axis, damping, effort, friction, lower, upper (+2 more)

### Community 38 - "PHASE 02: URDF/Xacro"
Cohesion: 0.22
Nodes (9): Acceptance criteria, Collision, Gripper, Isi package, Keputusan yang diterapkan, Massa, Menjalankan, Perubahan di PHASE 03 (+1 more)

### Community 39 - "link_4"
Cohesion: 0.22
Nodes (9): link_4, ixx, ixy, ixz, iyy, iyz, izz, mass (+1 more)

### Community 40 - "link_5"
Cohesion: 0.22
Nodes (9): link_5, ixx, ixy, ixz, iyy, iyz, izz, mass (+1 more)

### Community 41 - "right_gear"
Cohesion: 0.20
Nodes (9): right_gear, ixx, ixy, ixz, iyy, iyz, izz, mass (+1 more)

### Community 42 - "right_pivot"
Cohesion: 0.22
Nodes (9): right_pivot, ixx, ixy, ixz, iyy, iyz, izz, mass (+1 more)

### Community 43 - "PHASE 03: World dan Fisika Gazebo"
Cohesion: 0.25
Nodes (8): Acceptance criteria, Isi package `moveo_gazebo`, Masalah yang ditemukan, Menjalankan, Parameter fisika, Penggerak joint, PHASE 03: World dan Fisika Gazebo, Self-collision

### Community 44 - "PHASE 05: kinematika dan MoveIt 2"
Cohesion: 0.25
Nodes (8): FK dan IK, Hasil uji, Jangkauan, Menjalankan, PHASE 05: kinematika dan MoveIt 2, Singularitas, Struktur `moveo_moveit_config`, Yang perlu diingat

### Community 45 - "PHASE 06: perencanaan gerak dan penghindaran tabrakan"
Cohesion: 0.29
Nodes (7): Hasil uji, Menjalankan, Pengaturan penting, PHASE 06: perencanaan gerak dan penghindaran tabrakan, Rencana dibanding gerak nyata, Yang ditambahkan, Yang perlu diingat

### Community 46 - "gripper_joint"
Cohesion: 0.29
Nodes (7): gripper_joint, damping, effort, friction, lower, upper, velocity

### Community 47 - "PHASE 04: ros2_control"
Cohesion: 0.33
Nodes (6): Batas, Hasil uji, Menjalankan, PHASE 04: ros2_control, Struktur, Yang perlu diingat

## Knowledge Gaps
- **8 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `PHASE 01: Analisis Mekanik dan Desain 6-DOF` connect `PHASE 01: Analisis Mekanik dan Desain 6-DOF` to `README.md`?**
  _High betweenness centrality (0.074) - this node is a cross-community bridge._
- **Are the 3 inferred relationships involving `Sim` (e.g. with `sim()` and `test_effort_limit_joint_4()`) actually correct?**
  _`Sim` has 3 INFERRED edges - model-reasoned connections that need verification._
- **Should `test_moveit.py` be split into smaller, more focused modules?**
  _Cohesion score 0.06682692307692308 - nodes in this community are weakly interconnected._
- **Why does `moveit()` connect `numpy` to `PHASE 01: Analisis Mekanik dan Desain 6-DOF`?**
  _High betweenness centrality (0.074) - this node is a cross-community bridge._
- **Are the 12 inferred relationships involving `quaternion()` (e.g. with `.go()` and `test_exact_ik_and_grasp_range()`) actually correct?**
  _`quaternion()` has 12 INFERRED edges - model-reasoned connections that need verification._
- **Should `Sim` be split into smaller, more focused modules?**
  _Cohesion score 0.10384615384615385 - nodes in this community are weakly interconnected._
- **Why does `9. Risiko dan acceptance criteria` connect `PHASE 01: Analisis Mekanik dan Desain 6-DOF` to `numpy`?**
  _High betweenness centrality (0.073) - this node is a cross-community bridge._