# flexiv_mico_ultra_o (MJCF)

MuJoCo model of the Flexiv `mico_ultra_o`, generated from the same source as its URDF
(`urdf/MICO-Ultra-O.urdf`) and USD (`usd/mico_ultra_o/`), so all three describe the same
robot. Do not edit: changes are made in the generator and released with all
formats together.

- `flexiv_mico_ultra_o.xml`: the robot, fixed to the world at its base.
- `scene.xml`: the robot on a floor, with lights. Open it with
  `python -m mujoco.viewer --mjcf=scene.xml`.
- `assets/`: its visual and collision meshes.

The folder is self-contained, in the layout of
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie): copy it
anywhere. A tool attaches at the site `left_arm_attachment_site`, `right_arm_attachment_site`, on the flange. A head attaches at the site `body_neck_attachment_site`, on the neck flange.

## Joints and actuators

Each joint has a position actuator of the same name, with the position-control
gains of the real joint (`kp`, `kv`) and its torque limit (`forcerange`). The
joint armature is the reflected motor inertia. The order below is the qpos and
ctrl order, and the joint order of the robot's controller. The `home` keyframe
is the pose the robot's controller starts from.

| # | Joint | Home [rad or m] |
|---|-------|-----------------|
| 1 | `body_joint1` | 0 |
| 2 | `body_joint2` | 0 |
| 3 | `left_arm_joint1` | 0 |
| 4 | `left_arm_joint2` | -0.698132 |
| 5 | `left_arm_joint3` | 0 |
| 6 | `left_arm_joint4` | 1.570796 |
| 7 | `left_arm_joint5` | 1.570796 |
| 8 | `left_arm_joint6` | -1.570796 |
| 9 | `left_arm_joint7` | 0 |
| 10 | `right_arm_joint1` | 0 |
| 11 | `right_arm_joint2` | 0.698132 |
| 12 | `right_arm_joint3` | 0 |
| 13 | `right_arm_joint4` | -1.570796 |
| 14 | `right_arm_joint5` | -1.570796 |
| 15 | `right_arm_joint6` | 1.570796 |
| 16 | `right_arm_joint7` | 0 |

## Sensors

None.

