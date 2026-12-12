# Changelog

Every release of flexiv_sim_assets, newest first.

## v1.0.1

The models are the same as in v1.0.0: no geometry, joint or parameter changed. Each MJCF folder is now in the form of [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), which the robots are submitted to.

### Changed

- MJCF: each model's meshes lie flat in `assets/`, each file named as its mesh in the MJCF, e.g. `assets/Rizon-4_collision_link1.stl` instead of `assets/Rizon-4/collision/link1.stl`.
- MJCF: each model folder has a `CHANGELOG.md`, and a shorter README, which states the minimum MuJoCo, shows the model's picture and names the head or wrist sensor that fits the robot.
- `attach/`: the scripts name a mistyped gripper or head, or a robot whose URDF they cannot read, instead of stopping with a traceback.

## v1.0.0

This is the first release of flexiv_sim_assets, which publishes Flexiv's robot models for simulation in USD, MJCF and URDF.

### Added

- Robots:
  - Rizon: Rizon 4, Rizon 4M, Rizon 4R, Rizon 4s, Rizon 10, Rizon 10R and Rizon 10s.
  - Enlight: Enlight L and Enlight LL.
  - MICO: MICO Core, MICO Plus, MICO Ultra D, with a differential drive base, and MICO Ultra O, with an omnidirectional drive base.
  - AICO: AICO2-4, AICO2-4E, AICO2-4U, AICO2-10, AICO2-10E and AICO2-10U.
- USD: for Isaac Sim 6.1, SimReady Robot-Body-Runnable, with a `mujoco` Physics variant for the Newton backend and its MuJoCo solver.
- MJCF: for MuJoCo, each robot with position actuators and a `home` keyframe.
- URDF: each robot, with the meshes it shares with the MJCF.
- Rizon 4s and Rizon 10s: the wrist force-torque sensor is `link7_ft_sensor` in every format, read in the URDF and the USD as the force across that fixed joint, and in the MJCF from the sensors `link7_ft_sensor_force` and `link7_ft_sensor_torque` at that site.
- FT Sensor: Flexiv's add-on wrist force-torque sensor, in every format, in `wrist_sensors/`. `attach/add_ft_sensor.py` adds it to a Rizon 4, 4M, 4R, Rizon 10, 10R or AICO robot. The resulting arm is like a Rizon 4s or 10s, which have an integrated force-torque sensor: its sensor has the same names and is read the same way.
- Grav gripper: in every format, in `grippers/`. `attach/add_gripper.py` adds it to each arm of a robot, or to one arm.
- MICO Head: in every format, in `heads/`. `attach/add_head.py` adds it to a MICO robot.
- Calibration templates: nominal kinematics templates for calibration with Flexiv RDK, with the arm adapters of the Enlight LL.
- Calibration examples: a Rizon 4s and an Enlight LL, with their expected flange poses.
