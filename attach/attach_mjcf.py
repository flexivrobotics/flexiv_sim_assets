#!/usr/bin/env python3
"""Attach an accessory MJCF to a body of a robot MJCF: the MJCF implementation
of add_gripper.py, add_head.py and add_ft_sensor.py. Needs MuJoCo's Python
bindings (`pip install mujoco`).

For each mount, the accessory's root body is attached under the mount's frame,
a body of the robot, with MuJoCo's model editing (MjSpec): its bodies, joints,
geoms, sites, actuators, equality constraints, sensors, meshes and materials
are copied into the robot with the mount's prefix on their names, and its root
frame is the frame it mounts on. The `home` keyframe is the robot's, with each
accessory at its own `home`. The robot's bodies the accessory replaces, like the
mass of an arm's flange body a wrist sensor takes the place of, are removed.

With --merge, as for a wrist sensor, the accessory's root body merges into the
frame instead: the frame takes the root's name, with the prefix, loses its
attachment site, and the root's child bodies are attached under it, so the
accessory's body named as the frame, like a sensor's flange, takes its place,
with its own attachment site. Its meshes and materials are named with the
prefix and the accessory's model name, as they may be named as the robot's.

The output is a self-contained folder in MuJoCo Menagerie's layout, like the
robot's: the model, a scene.xml with the model on a floor, and assets/ with the
meshes of both.

  python attach_mjcf.py ../mjcf/flexiv_rizon_4/flexiv_rizon_4.xml \\
      ../mjcf/grippers/flexiv_grav/flexiv_grav.xml --mount flange gripper_ \\
      -o ../mjcf/flexiv_rizon_4_with_grav/flexiv_rizon_4_with_grav.xml
"""

import argparse
import os
import shutil
import sys
import xml.etree.ElementTree as ET

import mujoco

from attach_common import ATTACHMENT_SITE, MJCF_HOME_KEY as HOME_KEY


def _copy_assets(model_path, output_dir):
    """Copy the meshes of an MJCF model, its meshdir, into output_dir's."""
    spec = mujoco.MjSpec.from_file(model_path)
    source = os.path.join(os.path.dirname(os.path.abspath(model_path)), spec.meshdir)
    target = os.path.join(output_dir, spec.meshdir)
    if os.path.isdir(source):
        shutil.copytree(source, target, dirs_exist_ok=True)


def _key_values(model, key_name):
    """{joint name: qpos} and {actuator name: ctrl} of a keyframe, or empty
    ones without it. A joint of more than one qpos is keyed by its name too,
    with all of its values."""
    key = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, key_name)
    if key < 0:
        return {}, {}
    qpos, ctrl = {}, {}
    for joint in range(model.njnt):
        start = model.jnt_qposadr[joint]
        end = model.jnt_qposadr[joint + 1] if joint + 1 < model.njnt else model.nq
        qpos[model.joint(joint).name] = model.key_qpos[key][start:end].tolist()
    for actuator in range(model.nu):
        ctrl[model.actuator(actuator).name] = float(model.key_ctrl[key][actuator])
    return qpos, ctrl


def _rename(spec, old, new):
    """Give the bodies, joints, sites, geoms, sensors, actuators and equality
    constraints of a spec whose names start with old the prefix new instead,
    with every reference to them."""
    def renamed(name):
        return new + name[len(old):] if name and name.startswith(old) else name

    for elements in (spec.bodies, spec.joints, spec.sites, spec.geoms, spec.sensors, spec.actuators,
                     spec.equalities):
        for element in elements:
            element.name = renamed(element.name)
    for sensor in spec.sensors:
        sensor.objname, sensor.refname = renamed(sensor.objname), renamed(sensor.refname)
    for actuator in spec.actuators:
        actuator.target = renamed(actuator.target)
    for equality in spec.equalities:
        equality.name1, equality.name2 = renamed(equality.name1), renamed(equality.name2)


def _merge(robot, body, accessory, prefix):
    """Merge the accessory's root body into a body of the robot: the body
    takes the root's name, with prefix, and loses its attachment sites, and
    the root's child bodies are attached under it."""
    root = accessory.worldbody.first_body()
    for site in list(body.sites):
        if site.name.endswith(ATTACHMENT_SITE):
            robot.delete(site)
    body.name = prefix + root.name
    children = []
    child = root.first_body()
    while child is not None:
        children.append(child.name)
        child = root.next_body(child)
    scratch = prefix + accessory.modelname + "_"
    for name in children:
        body.add_frame().attach_body(accessory.body(name), scratch, "")
    _rename(robot, scratch, prefix)


def attach(robot_path, accessory_path, mounts, output_path, removed=(), merge=False):
    """Write output_path: the robot MJCF with the accessory MJCF attached under
    each mount's frame, a (frame, prefix) pair, and without the robot's bodies
    removed, each without joints or bodies of its own, with its meshes and a
    scene in the same folder. With merge, the accessory's root merges into the
    frame, which takes its name. Raises ValueError if a frame or a removed body
    is not a body of the robot."""
    robot = mujoco.MjSpec.from_file(robot_path)
    robot_home = _key_values(robot.compile(), HOME_KEY)
    # One home keyframe, written below: the robot's, with each accessory at its
    # own home. Deleted before any body, which MuJoCo 3.x would otherwise keep
    # them for, hidden from robot.keys, so the new home would repeat the name.
    for key in list(robot.keys):
        robot.delete(key)
    for name in removed:
        body = robot.body(name)
        if body is None:
            raise ValueError(f"{robot_path} has no body {name} to remove.")
        if body.first_body() is not None or body.first_joint() is not None:
            raise ValueError(f"{robot_path}: {name} has bodies or joints of its own, so it cannot be removed.")
        robot.delete(body)
    # The models carry their inertia: a body without one, like a fingertip,
    # has none, rather than one from its geoms
    inertia_from_geom = robot.compiler.inertiafromgeom
    accessory_model = mujoco.MjSpec.from_file(accessory_path).compile()
    accessory_home = _key_values(accessory_model, HOME_KEY)

    for frame, prefix in mounts:
        body = robot.body(frame)
        if body is None:
            raise ValueError(f"{robot_path} has no body {frame} to mount on.")
        # A fresh copy each time: attaching moves the accessory's elements.
        # Without its keyframes, which would come along with the prefix: the
        # home keyframe below has the accessory's home.
        accessory = mujoco.MjSpec.from_file(accessory_path)
        for key in list(accessory.keys):
            accessory.delete(key)
        if merge:
            _merge(robot, body, accessory, prefix)
        else:
            body.add_frame().attach_body(accessory.worldbody.first_body(), prefix, "")

    model = robot.compile()
    qpos, ctrl = dict(robot_home[0]), dict(robot_home[1])
    for _, prefix in mounts:
        qpos.update({prefix + name: value for name, value in accessory_home[0].items()})
        ctrl.update({prefix + name: value for name, value in accessory_home[1].items()})
    if model.nq:
        home_qpos = model.qpos0.tolist()
        for joint in range(model.njnt):
            values = qpos.get(model.joint(joint).name)
            if values is not None:
                start = model.jnt_qposadr[joint]
                home_qpos[start:start + len(values)] = values
        home_ctrl = [ctrl.get(model.actuator(actuator).name, 0.0) for actuator in range(model.nu)]
        robot.add_key(name=HOME_KEY, qpos=home_qpos, ctrl=home_ctrl)

    output_dir = os.path.dirname(os.path.abspath(output_path))
    name = os.path.splitext(os.path.basename(output_path))[0]
    robot.modelname = name
    os.makedirs(output_dir, exist_ok=True)
    _copy_assets(robot_path, output_dir)
    _copy_assets(accessory_path, output_dir)
    root = ET.fromstring(robot.to_xml())
    if inertia_from_geom == mujoco.mjtInertiaFromGeom.mjINERTIAFROMGEOM_FALSE:
        # MuJoCo 3.x leaves it out of the XML it writes
        root.find("compiler").set("inertiafromgeom", "false")
    ET.indent(root, space="  ")
    ET.ElementTree(root).write(output_path, encoding="unicode")

    # The robot's scene, around this model
    scene = os.path.join(os.path.dirname(os.path.abspath(robot_path)), "scene.xml")
    if os.path.exists(scene):
        with open(scene) as f:
            text = f.read()
        text = text.replace(f'file="{os.path.basename(robot_path)}"', f'file="{os.path.basename(output_path)}"')
        text = text.replace(f'model="{os.path.splitext(os.path.basename(robot_path))[0]} scene"',
                            f'model="{name} scene"')
        with open(os.path.join(output_dir, "scene.xml"), "w") as f:
            f.write(text)

    # Check that the folder loads on its own
    mujoco.MjModel.from_xml_path(output_path)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("robot", help="the robot MJCF")
    parser.add_argument("accessory", help="the accessory MJCF")
    parser.add_argument("--mount", nargs=2, action="append", required=True, metavar=("FRAME", "PREFIX"),
                        help="a body of the robot to attach the accessory to, and the prefix of the "
                             "accessory's names there; repeat for several")
    parser.add_argument("--remove", action="append", default=[], metavar="BODY",
                        help="a body of the robot the accessory replaces, to leave out; repeat for several")
    parser.add_argument("--merge", action="store_true",
                        help="merge the accessory's root into the frame, which takes its name")
    parser.add_argument("-o", "--output", required=True, help="the MJCF to write, in a folder of its own")
    args = parser.parse_args(argv)
    attach(args.robot, args.accessory, [tuple(mount) for mount in args.mount], args.output, args.remove,
           args.merge)
    return 0


if __name__ == "__main__":
    sys.exit(main())
