# flexiv_grav (MJCF)

MuJoCo model of the Flexiv `grav` gripper, generated from the same source as
its URDF, `urdf/grippers/Grav.urdf`, and its USD, `usd/grippers/grav/`, so all three describe the same part.
Do not edit: changes are made in the generator and released with all formats
together.

- `flexiv_grav.xml`: the gripper on its own, fixed to the world at its base.
- `scene.xml`: the gripper on a floor, with lights.
- `assets/`: its visual and collision meshes.

To add it to a robot it fits, run `attach/add_gripper.py` from the root of this
repo; `python attach/add_gripper.py --list` lists the robots it fits. Its root body
has its origin at its mount, so it can also be attached at a robot's site with
MuJoCo's `MjSpec`: see `attach/README.md`.

## Joints

A joint that follows another (`<mimic>` in the URDF) is held to it by an
`<equality joint>` and has no actuator. The order below is the qpos order; the
`home` keyframe is the pose the accessory starts from.

| # | Joint | Driven by | Home [rad or m] |
|---|-------|-----------|-----------------|
| 1 | `left_outer_knuckle_joint` | follows | 0 |
| 2 | `left_inner_finger_joint` | follows | 0 |
| 3 | `left_inner_knuckle_joint` | follows | 0 |
| 4 | `right_outer_knuckle_joint` | follows | 0 |
| 5 | `right_inner_finger_joint` | follows | 0 |
| 6 | `right_inner_knuckle_joint` | follows | 0 |
| 7 | `finger_width_joint` | position actuator | 0.0165 |
