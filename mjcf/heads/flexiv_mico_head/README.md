# flexiv_mico_head (MJCF)

MuJoCo model of the Flexiv `mico_head` head, generated from the same source as
its URDF, `urdf/heads/MICO-Head.urdf`, and its USD, `usd/heads/mico_head/`, so all three describe the same part.
Do not edit: changes are made in the generator and released with all formats
together.

- `flexiv_mico_head.xml`: the head on its own, fixed to the world at its base.
- `scene.xml`: the head on a floor, with lights.
- `assets/`: its visual and collision meshes.

A head is used only on a robot it fits, not on its own: these files are what the script below adds to it.

To add it to a robot it fits, run `attach/add_head.py` from the root of this
repo; `python attach/add_head.py --list` lists the robots it fits. Its root body
has its origin at its mount, so it can also be attached at a robot's site with
MuJoCo's `MjSpec`: see `attach/README.md`.

## Joints

A joint that follows another (`<mimic>` in the URDF) is held to it by an
`<equality joint>` and has no actuator. The order below is the qpos order; the
`home` keyframe is the pose the accessory starts from.

| # | Joint | Driven by | Home [rad or m] |
|---|-------|-----------|-----------------|
| | None. | | |
