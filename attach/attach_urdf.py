#!/usr/bin/env python3
"""Attach an accessory URDF to a frame of a robot URDF: the URDF implementation
of add_gripper.py, add_head.py and add_ft_sensor.py. Needs only the Python
standard library.

For each mount, the accessory's links, joints and materials are copied into the
robot with the mount's prefix on their names, and its root link is fixed to
the mount's frame, a link of the robot, by a fixed joint with no offset: the
accessory's root frame is the frame it mounts on. The meshes of both are
referenced relative to the output file, so it loads from wherever it is
written. The robot's links the accessory replaces, like the mass of an arm's
flange body a wrist sensor takes the place of, are removed with their joints.

With --merge, as for a wrist sensor, the accessory's root link merges into the
frame instead: the frame takes the root's name, with the prefix, and the
accessory's joints from its root start at the frame, so the accessory's link
named as the frame, like a sensor's flange, takes its place.

  python attach_urdf.py ../urdf/Rizon-4.urdf ../urdf/grippers/Grav.urdf \\
      --mount flange gripper_ -o ../urdf/Rizon-4-with-Grav.urdf
"""

import argparse
import copy
import os
import sys
import xml.etree.ElementTree as ET


def _root_link(robot):
    """The link of a URDF that is no joint's child."""
    children = {joint.find("child").get("link") for joint in robot.findall("joint")}
    roots = [link.get("name") for link in robot.findall("link") if link.get("name") not in children]
    if len(roots) != 1:
        raise ValueError(f"The URDF {robot.get('name')} has {len(roots)} root links {roots}, not one.")
    return roots[0]


def _rebase_meshes(elements, source_dir, output_dir):
    """Point every relative mesh filename of elements, relative to source_dir,
    at the same file from output_dir."""
    for element in elements:
        for mesh in element.iter("mesh"):
            filename = mesh.get("filename")
            if filename and "://" not in filename and not os.path.isabs(filename):
                path = os.path.normpath(os.path.join(source_dir, filename))
                mesh.set("filename", os.path.relpath(path, output_dir).replace(os.sep, "/"))


def _prefixed(accessory, prefix):
    """Copies of an accessory's links, joints and materials, each renamed with
    prefix, with every reference to them renamed too."""
    links = [copy.deepcopy(link) for link in accessory.findall("link")]
    joints = [copy.deepcopy(joint) for joint in accessory.findall("joint")]
    materials = [copy.deepcopy(material) for material in accessory.findall("material")]
    for link in links:
        link.set("name", prefix + link.get("name"))
    for joint in joints:
        joint.set("name", prefix + joint.get("name"))
        for tag in ("parent", "child"):
            joint.find(tag).set("link", prefix + joint.find(tag).get("link"))
        mimic = joint.find("mimic")
        if mimic is not None:
            mimic.set("joint", prefix + mimic.get("joint"))
    named = {material.get("name") for material in materials}
    for material in materials:
        material.set("name", prefix + material.get("name"))
    # A visual's reference to a top-level material; a named material defined
    # in the visual itself is renamed as well, so it cannot clash
    for link in links:
        for material in link.iter("material"):
            if material.get("name") and (material.get("name") in named or len(material)):
                material.set("name", prefix + material.get("name"))
    return links, joints, materials


def _remove_link(robot, name, robot_path):
    """Remove a leaf link of a robot URDF, and the joint to it. Raises
    ValueError if there is none, or other links hang off it."""
    link = robot.find(f"link[@name='{name}']")
    if link is None:
        raise ValueError(f"{robot_path} has no link {name} to remove.")
    if any(joint.find("parent").get("link") == name for joint in robot.findall("joint")):
        raise ValueError(f"{robot_path}: other links hang off {name}, so it cannot be removed.")
    for joint in robot.findall("joint"):
        if joint.find("child").get("link") == name:
            robot.remove(joint)
    robot.remove(link)


def _rename_link(robot, old, new):
    """Rename a link of a robot URDF, and the joints' references to it."""
    robot.find(f"link[@name='{old}']").set("name", new)
    for joint in robot.findall("joint"):
        for tag in ("parent", "child"):
            if joint.find(tag).get("link") == old:
                joint.find(tag).set("link", new)


def _same_material(robot, element):
    """Whether element is a material the robot already defines, alike."""
    if element.tag != "material":
        return False
    own = robot.find(f"material[@name='{element.get('name')}']")
    return own is not None and _canonical(own) == _canonical(element)


def _canonical(element):
    """An element's tag, attributes and children, whitespace aside."""
    return (element.tag, sorted(element.attrib.items()), [_canonical(child) for child in element])


def attach(robot_path, accessory_path, mounts, output_path, removed=(), merge=False):
    """Write output_path: the robot URDF with the accessory URDF fixed to each
    mount's frame, a (frame, prefix) pair, and without the robot's links
    removed, each a leaf, and their joints. With merge, the accessory's root
    merges into the frame, which takes its name. Raises ValueError if a frame
    or a removed link is not a link of the robot, or a name would clash."""
    robot_tree = ET.parse(robot_path)
    robot = robot_tree.getroot()
    for name in removed:
        _remove_link(robot, name, robot_path)
    accessory = ET.parse(accessory_path).getroot()
    output_dir = os.path.dirname(os.path.abspath(output_path))
    _rebase_meshes([robot], os.path.dirname(os.path.abspath(robot_path)), output_dir)
    accessory_root = _root_link(accessory)

    names = {element.get("name") for element in robot if element.tag in ("link", "joint", "material")}
    insert_at = max((index for index, element in enumerate(robot) if element.tag in ("link", "joint")),
                    default=len(robot) - 1) + 1
    for frame, prefix in mounts:
        if robot.find(f"link[@name='{frame}']") is None:
            raise ValueError(f"{robot_path} has no link {frame} to mount on.")
        links, joints, materials = _prefixed(accessory, prefix)
        _rebase_meshes(links, os.path.dirname(os.path.abspath(accessory_path)), output_dir)
        if merge:
            # The frame is the root, whose joints already name it with the prefix
            _rename_link(robot, frame, prefix + accessory_root)
            names.discard(frame)
            names.add(prefix + accessory_root)
            links = [link for link in links if link.get("name") != prefix + accessory_root]
            added = materials + links + joints
        else:
            mount = ET.Element("joint", name=f"{frame}_to_{prefix}{accessory_root}", type="fixed")
            ET.SubElement(mount, "origin", xyz="0 0 0", rpy="0 0 0")
            ET.SubElement(mount, "parent", link=frame)
            ET.SubElement(mount, "child", link=prefix + accessory_root)
            added = materials + links + [mount] + joints
        # A material the robot defines the same is shared, not repeated
        added = [element for element in added if not _same_material(robot, element)]
        clashes = sorted(names & {element.get("name") for element in added})
        if clashes:
            raise ValueError(f"Mounting on {frame} with prefix {prefix!r} would repeat the names {clashes}.")
        names.update(element.get("name") for element in added)
        for element in added:
            robot.insert(insert_at, element)
            insert_at += 1

    robot.set("name", os.path.splitext(os.path.basename(output_path))[0])
    robot.insert(0, ET.Comment(f" {os.path.basename(robot_path)} with {os.path.basename(accessory_path)}"
                               ", written by attach/. "))
    ET.indent(robot_tree, space="  ")
    os.makedirs(output_dir, exist_ok=True)
    robot_tree.write(output_path, xml_declaration=True, encoding="utf-8")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("robot", help="the robot URDF")
    parser.add_argument("accessory", help="the accessory URDF")
    parser.add_argument("--mount", nargs=2, action="append", required=True, metavar=("FRAME", "PREFIX"),
                        help="a link of the robot to fix the accessory to, and the prefix of the "
                             "accessory's names there; repeat for several")
    parser.add_argument("--remove", action="append", default=[], metavar="LINK",
                        help="a link of the robot the accessory replaces, to leave out; repeat for several")
    parser.add_argument("--merge", action="store_true",
                        help="merge the accessory's root into the frame, which takes its name")
    parser.add_argument("-o", "--output", required=True, help="the URDF to write")
    args = parser.parse_args(argv)
    attach(args.robot, args.accessory, [tuple(mount) for mount in args.mount], args.output, args.remove,
           args.merge)
    return 0


if __name__ == "__main__":
    sys.exit(main())
