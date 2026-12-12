# Flexiv Sim Assets

[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](https://www.apache.org/licenses/LICENSE-2.0.html)

Simulation models of Flexiv robots, in three formats:

| Format | For                          | Folder                 |
| ------ | ---------------------------- | ---------------------- |
| USD    | NVIDIA Isaac Sim             | `usd/<robot>/`         |
| MJCF   | MuJoCo                       | `mjcf/flexiv_<robot>/` |
| URDF   | any URDF tool; no ROS needed | `urdf/<Robot>.urdf`    |

For ROS, use [flexiv_description](https://github.com/flexivrobotics/flexiv_description) instead.

The robots ship without a gripper, a head or an add-on wrist sensor. A script adds the [Grav gripper, a head or the FT Sensor](#grippers-heads-and-wrist-sensors) to a robot.

## Robots

Each format names a robot from its product name, e.g. Rizon 4:

- **USD**: `usd/rizon_4/`
- **MJCF**: `mjcf/flexiv_rizon_4/`
- **URDF**: `urdf/Rizon-4.urdf`, with its meshes in `meshes/Rizon-4/`

| Robot               | Arms | External axes | Payload   | Product page                                |
| ------------------- | ---- | ------------- | --------- | ------------------------------------------- |
| Rizon 4, 4M, 4R, 4s | 1    | none          | 4 kg      | https://www.flexiv.com/product/rizon        |
| Rizon 10, 10R, 10s  | 1    | none          | 10 kg     | https://www.flexiv.com/product/rizon        |
| Enlight L           | 1    | none          | 5 kg      | https://www.flexiv.com/product/enlight      |
| Enlight LL          | 2    | none          | 2 x 5 kg  | https://www.flexiv.com/product/enlight      |
| MICO Core           | 2    | none          | 2 x 5 kg  | https://www.flexiv.com/product/robot-system |
| MICO Plus           | 2    | 2             | 2 x 5 kg  | https://www.flexiv.com/product/robot-system |
| MICO Ultra D, O     | 2    | 2             | 2 x 5 kg  | https://www.flexiv.com/product/robot-system |
| AICO2-4, 4E, 4U     | 2    | 2             | 2 x 4 kg  | https://www.flexiv.com/product/robot-system |
| AICO2-10, 10E, 10U  | 2    | 2             | 2 x 10 kg | https://www.flexiv.com/product/robot-system |

Model suffixes:

- M: [M]edical version
- R: [R]ight arm, a mirror of the standard left arm
- s: with a wrist force-torque [s]ensor
- E: C[E] version
- U: [U]L version
- D: [D]ifferential drive base
- O: [O]mnidirectional drive base

## Grippers, heads and wrist sensors

| Model     | Kind                      | Fits                                                             |
| --------- | ------------------------- | ---------------------------------------------------------------- |
| Grav      | gripper                   | every robot, on each arm                                         |
| MICO Head | head                      | MICO Core, MICO Plus, MICO Ultra D, MICO Ultra O                 |
| FT Sensor | wrist force-torque sensor | Rizon 4, 4M, 4R, Rizon 10, 10R, and the AICO robots, on each arm |

To add a gripper, a head or the FT Sensor to a robot, run `attach/add_gripper.py`, `attach/add_head.py` or `attach/add_ft_sensor.py`. Each writes a copy of the robot with the model, in every format, next to the robot:

    python attach/add_gripper.py rizon_4              # urdf/Rizon-4-with-Grav.urdf, mjcf/flexiv_rizon_4_with_grav/, usd/rizon_4_with_grav/
    python attach/add_gripper.py mico_core --arm left # on one arm of a robot with two; without --arm, on each
    python attach/add_head.py mico_core               # the head that fits the robot
    python attach/add_ft_sensor.py rizon_4            # urdf/Rizon-4-with-FT-Sensor.urdf, mjcf/flexiv_rizon_4_with_ft_sensor/, usd/rizon_4_with_ft_sensor/

The FT Sensor replaces the flange body of the arm it goes on: the robot with it has the sensor's mass in place of the flange body's, the sensor of a Rizon 4s, at the joint `link7_ft_sensor`, and the sensor's flange as its `flange`. Add a gripper after the sensor: `python attach/add_gripper.py rizon_4_with_ft_sensor`. The Rizon 4s and Rizon 10s have a wrist sensor of their own.

What each format needs, and how to attach a model by hand, is in [attach/README.md](attach/README.md).

## Layout

```
usd/<robot>/<robot>.usda          Isaac Sim asset: open this file
usd/<robot>/payloads/             its layers, with the geometry embedded
mjcf/flexiv_<robot>/              MuJoCo model, self-contained:
  flexiv_<robot>.xml                the robot
  scene.xml                         the robot on a floor, with lights
  README.md                         its joints and sensors, the minimum MuJoCo, and how it was made
  CHANGELOG.md, LICENSE             as MuJoCo Menagerie has them in each model's folder
  assets/                           its meshes
urdf/<Robot>.urdf                 URDF
meshes/<Robot>/                   visual and collision meshes of the URDF
<format>/grippers/                the grippers, in each format
<format>/heads/                   the heads, in each format
<format>/wrist_sensors/           the FT Sensor, in each format
attach/                           the scripts that add a gripper, a head or the FT Sensor to a robot
kinematics/<robot>.yaml           nominal kinematics, the template for calibration
calibration_examples/             calibrated examples and their expected kinematics
```

## Usage

Clone the repo, or download a release's source archive.

**Isaac Sim:** open or reference `usd/<robot>/<robot>.usda`. Each asset follows NVIDIA's SimReady Robot-Body-Runnable profile, with the real joints' gains and motor armature, and the home pose as the drive targets. Flexiv's [Isaac Sim workspace](https://github.com/flexivrobotics/isaac_sim_ws) includes this repo as its `assets/` folder. The `Physics` variant set picks the physics setup:

- `physx` (the default): for PhysX.
- `mujoco`: for the Newton backend with its MuJoCo solver, with the joints' armature and no self-collision.
- `physics`: the engine-neutral USD physics only.
- `none`: no physics.

**MuJoCo:** `python -m mujoco.viewer --mjcf=mjcf/flexiv_rizon_4/scene.xml`. Each joint has its motor's armature and a position actuator with the real joint's gains and torque limit, and the `home` keyframe is the pose the robot's controller starts from. See each robot's `mjcf/flexiv_<robot>/README.md`.

**URDF:** load `urdf/<Robot>.urdf` in any URDF tool. Keep `urdf/` and `meshes/` together.

## Calibration

The models have each robot type's nominal kinematics. To simulate a calibrated robot, [Flexiv RDK](https://github.com/flexivrobotics/flexiv_rdk)'s `Model.SyncKinematicsYAML()` fills in `kinematics/<robot>.yaml` with the robot's calibrated kinematics, for a simulator to apply to the model. `calibration_examples/` has calibrated examples and the flange poses they give, to test a simulator with.

## Compatibility

Each release is checked with these versions. Newer ones are expected to work; older ones are not tested.

- USD: Isaac Sim 6.1.0, with PhysX and with the Newton backend's MuJoCo solver.
- MJCF: MuJoCo 4.0.1 and 3.11.0.
- URDF: any URDF tool.

The changes of every release are in [CHANGELOG.md](CHANGELOG.md).

## License

[Apache License 2.0](LICENSE).
