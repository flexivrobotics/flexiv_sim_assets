# flexiv_enlight_l (MJCF)

MuJoCo model of the Flexiv `enlight_l`, generated from the same source as its URDF
(`urdf/Enlight-L.urdf`) and USD (`usd/enlight_l/`), so all three describe the same
robot. Do not edit: changes are made in the generator and released with all
formats together.

- `flexiv_enlight_l.xml`: the robot, fixed to the world at its base.
- `scene.xml`: the robot on a floor, with lights. Open it with
  `python -m mujoco.viewer --mjcf=scene.xml`.
- `assets/`: its visual and collision meshes.

The folder is self-contained, in the layout of
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie): copy it
anywhere. A tool attaches at the site `attachment_site`, on the flange.

## Joints and actuators

Each joint has a position actuator of the same name, with the position-control
gains of the real joint (`kp`, `kv`) and its torque limit (`forcerange`). The
joint armature is the reflected motor inertia. The order below is the qpos and
ctrl order, and the joint order of the robot's controller. The `home` keyframe
is the pose the robot's controller starts from.

| # | Joint | Home [rad or m] |
|---|-------|-----------------|
| 1 | `joint1` | 0 |
| 2 | `joint2` | -0.6981317 |
| 3 | `joint3` | 0 |
| 4 | `joint4` | 1.57079632679 |
| 5 | `joint5` | 0 |
| 6 | `joint6` | -0.872664626 |
| 7 | `joint7` | 0 |

## Sensors

None.

