# flexiv_ft_sensor (MJCF)

MuJoCo model of the Flexiv `ft_sensor` wrist sensor, generated from the same source as
its URDF, `urdf/wrist_sensors/FT-Sensor.urdf`, and its USD, `usd/wrist_sensors/ft_sensor/`, so all three describe the same part.
Do not edit: changes are made in the generator and released with all formats
together.

- `flexiv_ft_sensor.xml`: the wrist sensor on its own, fixed to the world at its base.
- `scene.xml`: the wrist sensor on a floor, with lights.
- `assets/`: its visual and collision meshes.

A wrist sensor is used only on a robot it fits, not on its own: these files are what the script below adds to it.

To add it to a robot it fits, run `attach/add_ft_sensor.py` from the root of this
repo; `python attach/add_ft_sensor.py --list` lists the robots it fits. Its root body
has its origin at its mount, so it can also be attached at a robot's site with
MuJoCo's `MjSpec`: see `attach/README.md`.

It replaces the flange body of the arm it goes on, so `attach/add_ft_sensor.py` also removes the arm's `link7_removable_shell`, which has that body's mass.

## Joints

A joint that follows another (`<mimic>` in the URDF) is held to it by an
`<equality joint>` and has no actuator. The order below is the qpos order; the
`home` keyframe is the pose the accessory starts from.

| # | Joint | Driven by | Home [rad or m] |
|---|-------|-----------|-----------------|
| | None. | | |

## Sensors

- `link7_ft_sensor_force`, `link7_ft_sensor_torque`: the wrist force-torque sensor, at site `link7_ft_sensor`
