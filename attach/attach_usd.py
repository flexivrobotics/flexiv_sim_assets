#!/usr/bin/env python3
"""Attach an accessory USD to a prim of a robot USD: the USD implementation of
add_gripper.py, add_head.py and add_ft_sensor.py. Needs OpenUSD's Python
bindings: Isaac Sim's Python, or `pip install usd-core`.

Writes a new layer, which references the robot and, for each mount, the
accessory under a prim named after the mount's prefix (e.g. gripper, or
left_gripper), so neither file is changed. The layer's folder holds a
copy of the robot's folder and of the accessory's, which it references, so the
folder is an asset of its own, as SimReady asks: the layer is in a folder of
its name (RC.003), with every file it references (AA.001).

  - the accessory is placed at the mount's frame, a prim of the robot such as
    its flange, at the robot's pose as authored (every joint at 0);
  - a fixed joint holds the accessory's root link to the robot's link that
    carries the frame, so the accessory joins the robot's articulation;
  - the accessory's own articulation root, robot schema and fixed joint to the
    world are removed;
  - the robot's Physics variant set picks the accessory's variant of the same
    name, so one selection sets up both;
  - the robot's links the accessory replaces, like the mass of an arm's flange
    body a wrist sensor takes the place of, are deactivated, with the joints
    that hold them, and left out of the robot's lists of its links and joints.

With --merge, as for a wrist sensor, the accessory's root link takes the place
of the frame: a link of the robot, which is deactivated with the joint that
holds it, or a frame of a link, a site like an arm's flange, which is
deactivated. A fixed joint holds the root, named with the prefix, where the
frame was, named as the joint that held it, or for a site as the URDF names
the joint to it, like link7_to_flange, so the accessory's link named as the
frame, like a sensor's flange, takes its place. The accessory is under a prim named after the
prefix and its asset, like left_arm_ft_sensor.

The accessory's links, frames and joints are renamed with the mount's prefix,
e.g. left_gripper_finger_width_joint, as in the URDF and the MJCF:
Isaac Sim names an articulation's joints and links by their prims' names, so
two grippers on one robot need distinct ones. The layer renames them with
relocates, which need OpenUSD 24.03 or newer.

  python attach_usd.py ../usd/rizon_4/rizon_4.usda ../usd/grippers/grav/grav.usda \\
      --mount flange gripper_ -o ../usd/rizon_4_with_grav/rizon_4_with_grav.usda
"""

import argparse
import os
import shutil
import sys

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics

PHYSICS_VARIANT_SET = "Physics"
# The schemas that make an asset a robot of its own, removed from an attached
# accessory, which becomes part of the robot's
ROOT_SCHEMAS = ("PhysicsArticulationRootAPI", "PhysxArticulationAPI", "NewtonArticulationRootAPI", "IsaacRobotAPI")
ROBOT_LINKS = "isaac:physics:robotLinks"
ROBOT_JOINTS = "isaac:physics:robotJoints"


def _is_rigid_body(prim):
    return prim.IsValid() and prim.HasAPI(UsdPhysics.RigidBodyAPI)


def _find(stage, name):
    """The prim of a name below the default prim; ValueError unless exactly one."""
    found = [prim for prim in Usd.PrimRange(stage.GetDefaultPrim()) if prim.GetName() == name]
    if len(found) != 1:
        raise ValueError(f"{stage.GetRootLayer().identifier} has {len(found)} prims named {name}, not one.")
    return found[0]


def _rigid_body_of(prim):
    """The rigid body a prim moves with: itself, or its nearest ancestor that
    is one."""
    while prim.IsValid() and not prim.IsPseudoRoot():
        if _is_rigid_body(prim):
            return prim
        prim = prim.GetParent()
    raise ValueError("no rigid body carries it; is the Physics variant 'none'?")


def _pose(matrix):
    """(position, rotation) of a rigid transform, as joint attribute values."""
    transform = Gf.Transform(matrix)
    return Gf.Vec3f(transform.GetTranslation()), Gf.Quatf(transform.GetRotation().GetQuat())


def _is_movable_joint(prim):
    return prim.GetTypeName() in ("PhysicsRevoluteJoint", "PhysicsPrismaticJoint")


def _world_joints(stage, root):
    """The joints of an asset that hold it to the world: one of their bodies is
    unset or no rigid body."""
    joints = []
    for prim in Usd.PrimRange(root):
        joint = UsdPhysics.Joint(prim)
        if not joint:
            continue
        bodies = [joint.GetBody0Rel().GetTargets(), joint.GetBody1Rel().GetTargets()]
        if any(not targets or not _is_rigid_body(stage.GetPrimAtPath(targets[0])) for targets in bodies):
            joints.append(prim)
    return joints


def _is_frame(prim):
    """A frame of a link, like a tool center point: an Xform with no geometry
    under it, below a rigid body."""
    if prim.GetTypeName() != "Xform" or _is_rigid_body(prim):
        return False
    if any(prim2.IsA(UsdGeom.Gprim) for prim2 in Usd.PrimRange(prim)):
        return False
    parent = prim.GetParent()
    return _is_rigid_body(parent)


def _renamed(accessory_root, world_joints):
    """The prims of the accessory that take the mount's prefix: its links (the
    rigid bodies), their frames, and its joints but those to the world."""
    return [prim.GetPath() for prim in Usd.PrimRange(accessory_root)
            if _is_rigid_body(prim) or _is_frame(prim) or (UsdPhysics.Joint(prim) and prim not in world_joints)]


def _copy_asset(path, output_dir):
    """Copy the folder of the asset whose interface layer is path into
    output_dir, without its thumbnails, replacing an earlier copy. Returns the
    copy's interface layer."""
    source = os.path.dirname(os.path.abspath(path))
    copy = os.path.join(output_dir, os.path.basename(source))
    shutil.rmtree(copy, ignore_errors=True)
    shutil.copytree(source, copy, ignore=shutil.ignore_patterns(".thumbs"))
    return os.path.join(copy, os.path.basename(path))


def _anchored(path, from_dir):
    """path relative to from_dir, beginning with "./" (SimReady AA.001: a bare
    relative path is resolved through the search paths)."""
    return "./" + os.path.relpath(os.path.abspath(path), from_dir).replace(os.sep, "/")


def _joints_holding(stage, body):
    """The joints of a stage that hold a rigid body."""
    joints = []
    for prim in Usd.PrimRange(stage.GetDefaultPrim()):
        joint = UsdPhysics.Joint(prim)
        if joint and body.GetPath() in joint.GetBody0Rel().GetTargets() + joint.GetBody1Rel().GetTargets():
            joints.append(prim)
    return joints


def _merged_frame(stage, frame, prefix):
    """(joint, body0) of a frame an accessory's root merges into: a link held
    by one joint, and the link at that joint's other end; or a frame of a link,
    a site like an arm's flange, and the joint name the URDF and the MJCF give
    it, the link's name, "_to_" and the frame's without the prefix, like
    link7_to_flange, and the link. (None, None) if it is neither."""
    if _is_rigid_body(frame):
        holding = _joints_holding(stage, frame)
        if len(holding) != 1:
            return None, None
        joint = UsdPhysics.Joint(holding[0])
        bodies01 = joint.GetBody0Rel().GetTargets() + joint.GetBody1Rel().GetTargets()
        return holding[0], stage.GetPrimAtPath(next(path for path in bodies01 if path != frame.GetPath()))
    if _is_frame(frame):
        link = frame.GetParent()
        name = frame.GetName()
        if prefix and name.startswith(prefix):
            name = name[len(prefix):]
        return f"{link.GetName()}_to_{name}", link
    return None, None


def attach(robot_path, accessory_path, mounts, output_path, removed=(), merge=False):
    """Write output_path: a layer with the robot USD and the accessory USD
    fixed at each mount's frame, a (frame, prefix) pair, and the robot's links
    removed deactivated, each a rigid body with no other link under it, with
    the joints that hold them. With merge, the accessory's root takes the place
    of the frame. Raises ValueError if a frame or a removed link is not a prim
    of the robot."""
    robot_stage = Usd.Stage.Open(robot_path)
    accessory_stage = Usd.Stage.Open(accessory_path)
    robot_root = robot_stage.GetDefaultPrim()
    accessory_root = accessory_stage.GetDefaultPrim()
    xforms = UsdGeom.XformCache()
    accessory_xforms = UsdGeom.XformCache()

    # The accessory's root link, the rigid body no other carries, and what to
    # take off it to attach it
    bodies = [prim for prim in Usd.PrimRange(accessory_root) if _is_rigid_body(prim)]
    roots = [prim for prim in bodies if not any(prim.GetPath().HasPrefix(other.GetPath()) and prim != other
                                                for other in bodies)]
    if len(roots) != 1:
        raise ValueError(f"{accessory_path} has {len(roots)} root links, not one.")
    accessory_base = roots[0]
    world_joints = _world_joints(accessory_stage, accessory_root)
    # The links that do not follow their parent prim, whose authored poses are
    # in the accessory's frame
    reset_links = [prim for prim in Usd.PrimRange(accessory_root)
                   if UsdGeom.Xformable(prim) and UsdGeom.Xformable(prim).GetResetXformStack()]
    accessory_joints = [prim for prim in Usd.PrimRange(accessory_root) if UsdPhysics.Joint(prim)
                        and prim not in world_joints]
    renamed = set(_renamed(accessory_root, world_joints))

    output_dir = os.path.dirname(os.path.abspath(output_path))
    name = os.path.splitext(os.path.basename(output_path))[0]
    os.makedirs(output_dir, exist_ok=True)
    robot_copy = _copy_asset(robot_path, output_dir)
    accessory_copy = _copy_asset(accessory_path, output_dir)
    layer = Sdf.Layer.CreateNew(output_path)
    layer.comment = (f"{os.path.basename(robot_path)} with {os.path.basename(accessory_path)}, "
                     "written by attach/.")
    stage = Usd.Stage.Open(layer)
    UsdGeom.SetStageMetersPerUnit(stage, UsdGeom.GetStageMetersPerUnit(robot_stage))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.GetStageUpAxis(robot_stage))
    UsdPhysics.SetStageKilogramsPerUnit(stage, UsdPhysics.GetStageKilogramsPerUnit(robot_stage))
    root = stage.DefinePrim(f"/{name}", "Xform")
    stage.SetDefaultPrim(root)
    root.GetReferences().AddReference(_anchored(robot_copy, output_dir))
    accessory_ref = _anchored(accessory_copy, output_dir)

    def in_robot(path):
        return path.ReplacePrefix(robot_root.GetPath(), root.GetPath())

    robot_variants = robot_root.GetVariantSets().GetVariantSet(PHYSICS_VARIANT_SET)
    accessory_variants = accessory_root.GetVariantSets().GetVariantSet(PHYSICS_VARIANT_SET)
    shared_variants = [variant for variant in robot_variants.GetVariantNames()
                       if variant in accessory_variants.GetVariantNames()]
    added_links, added_joints, relocates = [], [], []

    # The robot's links the accessory replaces, and the joints that hold them
    removed_links, removed_joints = [], []
    for name in removed:
        link = _find(robot_stage, name)
        if not _is_rigid_body(link):
            raise ValueError(f"{robot_path}: {name} is no rigid body, so it cannot be removed.")
        if any(_is_rigid_body(prim) for prim in Usd.PrimRange(link) if prim != link):
            raise ValueError(f"{robot_path}: other links are under {name}, so it cannot be removed.")
        removed_links.append(in_robot(link.GetPath()))
        removed_joints += [in_robot(joint.GetPath()) for joint in _joints_holding(robot_stage, link)]
    for path in removed_links + removed_joints:
        stage.OverridePrim(path).SetActive(False)

    for frame_name, prefix in mounts:
        frame = _find(robot_stage, frame_name)
        body0 = _rigid_body_of(frame)
        mount_joint_name = f"{frame_name}_to_{prefix}{accessory_base.GetName()}"
        mount_name = prefix.rstrip("_") or "accessory"
        if merge:
            # The frame makes way for the accessory's root, held where it was
            # by a joint named as the joint that held the frame
            frame_joint, body0 = _merged_frame(robot_stage, frame, prefix)
            if frame_joint is None:
                raise ValueError(f"{robot_path}: {frame_name} is neither a link held by one joint nor a frame of "
                                 "a link, to merge into.")
            mount_name = prefix + os.path.splitext(os.path.basename(accessory_path))[0]
            gone = [in_robot(frame.GetPath())]
            if isinstance(frame_joint, Usd.Prim):
                mount_joint_name = frame_joint.GetName()
                gone.append(in_robot(frame_joint.GetPath()))
            else:
                mount_joint_name = frame_joint
            removed_links.append(gone[0])
            removed_joints += gone[1:]
            for path in gone:
                stage.OverridePrim(path).SetActive(False)
        frame_world = xforms.GetLocalToWorldTransform(frame)
        local0 = frame_world * xforms.GetLocalToWorldTransform(body0).GetInverse()
        if stage.GetPrimAtPath(root.GetPath().AppendChild(mount_name)):
            raise ValueError(f"{robot_path} already has a prim {mount_name}; use another prefix.")
        mount = stage.DefinePrim(root.GetPath().AppendChild(mount_name), "Xform")
        mount.GetReferences().AddReference(accessory_ref)
        UsdGeom.Xformable(mount).MakeMatrixXform().Set(frame_world)

        def in_mount(path, mount=mount, prefix=prefix):
            """Where a prim of the accessory is in the output: under the mount,
            with the prefix on its name and its ancestors' that are renamed."""
            out = mount.GetPath()
            for ancestor in path.GetPrefixes()[accessory_root.GetPath().pathElementCount:]:
                out = out.AppendChild(prefix + ancestor.name if ancestor in renamed else ancestor.name)
            return out

        # The renames, each from where the renames of its ancestors put it
        relocates += [(in_mount(path.GetParentPath()).AppendChild(path.name), in_mount(path)) for path in renamed
                      if prefix]
        layer.relocates = relocates

        # Not a robot of its own: no articulation root, no joint to the world
        for schema in ROOT_SCHEMAS:
            mount.RemoveAppliedSchema(schema)
        for joint in world_joints:
            stage.OverridePrim(in_mount(joint.GetPath())).SetActive(False)
        # The links whose poses are authored in the accessory's frame, moved
        # to the mount's
        for link in reset_links:
            prim = stage.OverridePrim(in_mount(link.GetPath()))
            matrix = accessory_xforms.GetLocalToWorldTransform(link) * frame_world
            prim.CreateAttribute("xformOp:transform", Sdf.ValueTypeNames.Matrix4d).Set(matrix)
            prim.CreateAttribute("xformOpOrder", Sdf.ValueTypeNames.TokenArray, variability=Sdf.VariabilityUniform
                                 ).Set(["!resetXformStack!", "xformOp:transform"])
        # One Physics selection for the robot and the accessory
        for variant in shared_variants:
            path = root.GetPath().AppendVariantSelection(PHYSICS_VARIANT_SET, variant).AppendChild(mount_name)
            spec = Sdf.CreatePrimInLayer(layer, path)
            spec.variantSelections[PHYSICS_VARIANT_SET] = variant

        # The joint that holds the accessory's origin at the frame
        base = in_mount(accessory_base.GetPath())
        local1 = accessory_xforms.GetLocalToWorldTransform(accessory_base).GetInverse()
        joint = UsdPhysics.FixedJoint.Define(stage, mount.GetPath().AppendChild(mount_joint_name))
        joint.CreateBody0Rel().SetTargets([in_robot(body0.GetPath())])
        joint.CreateBody1Rel().SetTargets([base])
        position, rotation = _pose(local0)
        joint.CreateLocalPos0Attr().Set(position)
        joint.CreateLocalRot0Attr().Set(rotation)
        position, rotation = _pose(local1)
        joint.CreateLocalPos1Attr().Set(position)
        joint.CreateLocalRot1Attr().Set(rotation)
        added_links += [in_mount(prim.GetPath()) for prim in bodies]
        added_joints += [joint.GetPath()] + [in_mount(prim.GetPath()) for prim in accessory_joints]

    # The robot's list of its links and joints, if it has one, with the
    # accessories', and without the links and joints removed
    if robot_root.GetRelationship(ROBOT_LINKS):
        for rel_name, targets, gone in ((ROBOT_LINKS, added_links, removed_links),
                                        (ROBOT_JOINTS, added_joints, removed_joints)):
            rel = root.CreateRelationship(rel_name, custom=False)
            for target in targets:
                rel.AddTarget(target, Usd.ListPositionBackOfAppendList)
            for target in gone:
                rel.RemoveTarget(target)

    layer.Save()
    _check(output_path)


def _check(output_path):
    """Raise ValueError if the written layer does not compose."""
    stage = Usd.Stage.Open(output_path)
    errors = [str(error) for error in stage.GetCompositionErrors()]
    if errors:
        raise ValueError(f"{output_path} does not compose: {errors}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("robot", help="the robot USD")
    parser.add_argument("accessory", help="the accessory USD")
    parser.add_argument("--mount", nargs=2, action="append", required=True, metavar=("FRAME", "PREFIX"),
                        help="a prim of the robot to fix the accessory to, and the prefix that names "
                             "the accessory's prim there; repeat for several")
    parser.add_argument("--remove", action="append", default=[], metavar="LINK",
                        help="a link of the robot the accessory replaces, to deactivate; repeat for several")
    parser.add_argument("--merge", action="store_true",
                        help="put the accessory's root in the place of the frame, a link")
    parser.add_argument("-o", "--output", required=True, help="the USD layer to write")
    args = parser.parse_args(argv)
    attach(args.robot, args.accessory, [tuple(mount) for mount in args.mount], args.output, args.remove,
           args.merge)
    return 0


if __name__ == "__main__":
    sys.exit(main())
