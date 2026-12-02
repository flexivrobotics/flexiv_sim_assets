# Calibration examples

Calibrated robots with known answers, to test how a simulator applies a
robot's calibration. Each robot's kinematics are calibrated per unit, e.g. where
an Enlight LL's two arms are mounted. A simulator applies them to the nominal
model: the Isaac Sim workspace to the USD, a MuJoCo workspace to the MJCF, and
the ROS driver to the URDF. These examples let each of them check that it does
so the same way.

## Files

The Rizon 4s files come from one real Rizon 4s, pulled with two Flexiv RDK
calls, so they carry the same calibration:

- `Rizon4_calibrated_kinematics.example.yaml`: from `Model.SyncKinematicsYAML()`,
  on the `kinematics/rizon_4s.yaml` template.
- `Rizon4_calibrated.example.urdf`: from `Model.SyncURDF()`.

The Enlight LL files come from one simulated Enlight LL in Elements Studio,
whose arm adapters place the arms at y = +-0.2 m:

- `EnlightLL_calibrated_kinematics.example.yaml`: from `Model.SyncKinematicsYAML()`
  on the `kinematics/enlight_ll.yaml` template, whose `EXT_AXIS` section lists the
  arm adapters.
- `EnlightLL_calibrated.example.urdf`: the URDF its controller generated.

`expected_fk.yaml` gives, for each example, the pose of every arm's flange at a
few joint positions, computed from its calibrated kinematics YAML. The release
checks it against the example's URDF, so the two RDK outputs agree.

## Using them

To test a simulator's calibration:

1. Apply an example's calibrated kinematics YAML to the model of its robot.
2. For each case in `expected_fk.yaml`, set the joint positions `q` and compare
   each flange's pose in the robot's base frame with the expected one. The base
   frame is a single arm's `base_link`, or the body base of a robot with a body.

The URDFs keep RDK's `package://` mesh paths; only their kinematics are used.
