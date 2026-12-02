# Add a gripper, a head or a wrist sensor

The robots in this repo ship without a gripper, a head or an add-on wrist sensor. These are in the same formats as the robots, each in a folder of its kind. A gripper is a model of its own; a head or a wrist sensor is a part of the robot it fits, used only on a robot, so it has no USD thumbnail or MJCF picture:

| Model     | Kind         | Fits                                                           | USD                            | MJCF                                   | URDF                                |
| --------- | ------------ | -------------------------------------------------------------- | ------------------------------ | -------------------------------------- | ----------------------------------- |
| Grav      | gripper      | every arm's flange                                             | `usd/grippers/grav/`           | `mjcf/grippers/flexiv_grav/`           | `urdf/grippers/Grav.urdf`           |
| MICO Head | head         | MICO Core, MICO Plus, MICO Ultra D, MICO Ultra O               | `usd/heads/mico_head/`         | `mjcf/heads/flexiv_mico_head/`         | `urdf/heads/MICO-Head.urdf`         |
| FT Sensor | wrist sensor | the flange of each Rizon 4, 4M, 4R, Rizon 10, 10R and AICO arm | `usd/wrist_sensors/ft_sensor/` | `mjcf/wrist_sensors/flexiv_ft_sensor/` | `urdf/wrist_sensors/FT-Sensor.urdf` |

Three scripts write a copy of a robot with one, in every format, from the root of this repo:

    python attach/add_gripper.py rizon_4
    python attach/add_gripper.py mico_core --arm left --format mjcf
    python attach/add_head.py mico_core
    python attach/add_head.py --list
    python attach/add_ft_sensor.py rizon_4
    python attach/add_ft_sensor.py aico2_4 --arm right

Robots are named by their asset name, as `usd/` names them. `add_gripper.py` adds the Grav, or the gripper `--gripper` names, to each arm of the robot, or to the arm `--arm` names on a robot with two. `add_head.py` adds the head that fits the robot's neck: a robot takes at most one kind of head. `add_ft_sensor.py` adds the FT Sensor to each arm, or to the arm `--arm` names, in place of the arm's flange body ([below](#the-ft-sensor)).

| Option                     | Does                                                                                      |
| -------------------------- | ----------------------------------------------------------------------------------------- |
| `--format urdf\|mjcf\|usd` | Write one format only (default: all)                                                      |
| `--output-dir DIR`         | Write into `DIR/urdf/`, `DIR/mjcf/` and `DIR/usd/` instead of next to the robot           |
| `--list`                   | List the robots the script adds to, with what fits each                                   |
| `--gripper NAME`           | `add_gripper.py` only: the gripper (default: `grav`)                                      |
| `--arm left\|right`        | `add_gripper.py` and `add_ft_sensor.py`: one arm of a robot with two (default: every arm) |

The robot with the gripper or head is written next to the robot, named after both:

- `urdf/MICO-Core-with-MICO-Head.urdf`, which uses the robot's and the head's meshes in `meshes/`, so keep them where they are
- `mjcf/flexiv_mico_core_with_mico_head/`, a self-contained folder with its meshes and a `scene.xml`
- `usd/mico_core_with_mico_head/`, a self-contained folder: the layer `mico_core_with_mico_head.usda`, and copies of the robot's and the head's folders, which it references, so it is an asset of its own, as SimReady asks

## How a gripper or a head is attached

The model's root frame is fixed to a frame of the robot, its mount: a link of the URDF, a body of the MJCF and a prim of the USD, all of the same name: `flange` on a single arm, `left_arm_flange` and `right_arm_flange` on a robot with two arms, and `body_neck_flange` for a head. The model's links and joints are named with the mount's prefix, like `left_gripper_finger_width_joint`, in every format, so two of the same model keep apart: Isaac Sim, like the URDF and MJCF tools, names an articulation's joints and links by name, not by path. In the USD, the model is under a prim named after the prefix, like `left_gripper/`.

- **URDF:** the model's links and joints are added to the robot's, with a fixed joint from the mount.
- **MJCF:** the model's body is attached under the mount's body with MuJoCo's model editing, with its actuators, equality constraints and meshes. The `home` keyframe is the robot's with the model at its own home.
- **USD:** the model is referenced under the robot, placed at the mount, and held there by a fixed joint, so it joins the robot's articulation. Its links and joints are renamed with relocates, so the model's own files stay as they are. The robot's `Physics` variant also picks the model's.

## Attach it yourself

Each model's root frame is its mount, so it goes on the mount's frame with no offset.

**URDF:** add the model's links and joints to the robot's, renamed where a name is the robot's too (both have a `base_link`), each mesh path relative to the file you write, and a fixed joint from the mount:

```xml
<joint name="flange_to_gripper_base_link" type="fixed">
  <origin xyz="0 0 0" rpy="0 0 0"/>
  <parent link="flange"/>
  <child link="gripper_base_link"/>
</joint>
```

**MJCF:** as in [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), each robot has a site at each mount: `attachment_site` on a single arm's flange, `left_arm_attachment_site` and the like on a robot with two arms, and `body_neck_attachment_site` for a head. `MjSpec` attaches a model there in one call:

```python
import mujoco

robot = mujoco.MjSpec.from_file("mjcf/flexiv_rizon_4/flexiv_rizon_4.xml")
grav = mujoco.MjSpec.from_file("mjcf/grippers/flexiv_grav/flexiv_grav.xml")
robot.site("attachment_site").attach_body(grav.worldbody.first_body(), "gripper_", "")
model = robot.compile()
```

The robot's `home` keyframe then has the gripper's joints at 0, and the gripper's own comes along as `gripper_home`; `add_gripper.py` writes one `home` with both.

**USD:** reference the model's asset, like `usd/grippers/grav/grav.usda`, under the robot's prim, at the mount's pose; remove the model's articulation root and deactivate its fixed joint to the world; and hold its root link to the robot's link that carries the mount with a fixed joint. Rename its links and joints if the robot takes two. `attach_usd.py` does all of this, without changing either file.

## The FT Sensor

The FT Sensor is Flexiv's add-on wrist force-torque sensor. It replaces the flange body of the arm it goes on, the end of `link7` it is mounted in place of. So each arm it fits has the flange body's mass on a link of its own, fixed to `link7`, with no geometry: `link7_removable_shell`, named with the arm's prefix as its flange is, like `left_arm_link7_removable_shell`. `add_ft_sensor.py` finds the arms it fits by that link in the robot's URDF, and refuses a robot without one: the Rizon 4s and Rizon 10s, which have a wrist sensor of their own at the joint `link7_ft_sensor`, and the robots whose arms have no flange body to replace. `add_ft_sensor.py` writes the robot without it: in the URDF and the MJCF it is left out with its joint, and in the USD it is deactivated with its joint, and left out of the robot's lists of its links and joints. The robot then has the sensor's mass in place of the flange body's. The flange body's meshes stay on `link7`, inside the sensor's.

The sensor's links and joints have the names of the wrist sensor of a Rizon 4s, and take the arm's prefix, so an arm with the FT Sensor has the same wrist, and a program that reads a Rizon 4s's sensor reads it the same way. Its root, `ft_sensor_base_link`, is at the arm's flange, and takes its place: the arm's flange becomes `ft_sensor_base_link`, still at the end of the arm's `link7_to_flange`. From it:

- `link7_proximal`, from the face of `link7` the flange body is fixed to, 16 mm below the arm's flange, to the sensing frame;
- `link7_distal`, from the sensing frame, at the fixed joint `link7_ft_sensor`, which the sensor measures the wrench across;
- `flange`, 36 mm beyond the arm's flange, at `link7_distal_to_flange`: the robot's flange now, where a tool goes, so `add_gripper.py` adds a gripper to the robot with the sensor, like `rizon_4_with_ft_sensor`, on the sensor.

Add the sensor before a gripper: a flange takes one model, and the scripts refuse a mount that already has one.

The MJCF has a force and a torque sensor, `link7_ft_sensor_force` and `link7_ft_sensor_torque`, at the site `link7_ft_sensor` on `link7_distal`: they measure what everything beyond the sensing frame, a tool included, exerts on the rest of the robot, as the real sensor does. In the USD, read the force of the fixed joint `link7_ft_sensor`.

The scripts write the sensor's joints in the place of the arm's flange: in the URDF and the MJCF the arm's flange is renamed to `ft_sensor_base_link`, and in the USD, where the arm's flange is a site of `link7`, the site is deactivated, and a fixed joint `link7_to_flange`, as the URDF names it, holds the sensor's root to `link7` where the site was. To attach it by hand, add it as a gripper below, with a prefix of its own, and remove the arm's `link7_removable_shell` with its joint.

## The Grav gripper

The Grav's fingers open with `finger_width_joint`, the opening between them in meters, from 0 to 0.1, which has a position actuator (MJCF) or drive (USD). Its knuckles follow it: as `<mimic>` joints in the URDF, `<equality joint>` constraints in the MJCF, and mimic joints in the USD.

## Requirements

`add_gripper.py`, `add_head.py` and `add_ft_sensor.py` share `attach_common.py`, and write each format with its own script, which can also be run on its own with `--help`:

| Script           | Needs                                                                                |
| ---------------- | ------------------------------------------------------------------------------------ |
| `attach_urdf.py` | Python 3 only                                                                        |
| `attach_mjcf.py` | MuJoCo's Python bindings: `pip install mujoco`                                       |
| `attach_usd.py`  | OpenUSD 24.03 or newer, for relocates: Isaac Sim's Python, or `pip install usd-core` |

Run the scripts with Isaac Sim's Python for the USD, e.g. `<isaac_sim_root_dir>/python.sh attach/add_gripper.py rizon_4`.
