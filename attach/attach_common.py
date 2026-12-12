"""Which gripper, head or wrist sensor fits which Flexiv robot, and where, and
the code that writes a robot with one: the module add_gripper.py, add_head.py
and add_ft_sensor.py share. It has no command line of its own; run one of
those.

Robots, grippers, heads and wrist sensors are named by their asset name, as
usd/ names them (rizon_4, grav, mico_head, ft_sensor). fits() says which model
fits which robot, at which of its frames: a link of the URDF, a body of the
MJCF, a prim of the USD, all of the same name. A frame takes one model; its
links and joints are named with the mount's prefix, so two grippers on one
robot keep distinct names. Which robots a model fits, the robot's URDF says: a
gripper fits each arm's flange (gripper_mounts()), and a head a torso's neck
(neck_mounts()). A robot these scripts wrote with a model, like
rizon_10_with_ft_sensor, takes another on the mounts of its robot that are
free.

A wrist sensor replaces the flange body of the arm it goes on, so it fits every
arm that has one to replace, which the robot's URDF says: such an arm has a
link fixed to link7 with the mass of that body, and no geometry,
link7_removable_shell, named with the arm's prefix like its flange, e.g.
left_arm_link7_removable_shell next to left_arm_flange
(wrist_sensor_mounts()). The robot with the sensor is written without it
(removed_links()), so it has the mass of the sensor in place of the flange
body's. The flange body's meshes stay on link7, inside the sensor's. An arm with
a wrist sensor of its own, like Rizon 4s's, has none: its sensor is the fixed
joint link7_ft_sensor.

The sensor's links and joints are named as that sensor's, link7_proximal,
link7_ft_sensor, link7_distal, link7_distal_to_flange and flange, and take the
arm's prefix, so an arm with the sensor has the wrist an arm like Rizon 4s has.
Its root, ft_sensor_base_link, merges into the arm's flange (MERGES): the arm's
flange takes the root's name, and the sensor's flange the arm's flange's, so a
gripper goes on the sensor, at the arm's flange, as on any arm.

Each format has its own implementation, which attach() calls:
attach_urdf.py (no dependencies), attach_mjcf.py (needs mujoco) and
attach_usd.py (needs OpenUSD: Isaac Sim's Python, or `pip install usd-core`).
Each attaches any model to any frame, and can be run on its own.

The output is written next to the robot, and named after both, like the
robot's own files:
  urdf/MICO-Core-with-MICO-Head.urdf, which uses the robot's and the model's
    meshes in meshes/
  mjcf/flexiv_mico_core_with_mico_head/flexiv_mico_core_with_mico_head.xml,
    with copies of the meshes
  usd/mico_core_with_mico_head/mico_core_with_mico_head.usda, with copies of
    the robot's and the model's folders
"""

import collections
import importlib
import os
import re
import sys
import xml.etree.ElementTree as ET

# The root of this repo, with usd/, mjcf/, urdf/ and meshes/
REPO_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FORMATS = ("urdf", "mjcf", "usd")

# Where a gripper or head is fixed to a robot: frame, the name of the robot's
# link, body or prim; prefix, prepended to the name of each of the model's
# links and joints.
Mount = collections.namedtuple("Mount", ["frame", "prefix"])

# The names of the robots' frames. A robot of more than one component, like
# two arms on a body, names each link after its component, like
# left_arm_flange or body_neck_flange; a single arm names its links plainly,
# like flange. Each arm's flange is where a tool goes, and the body's neck
# flange where a head does.
BODY = "body"
ARM = "arm"
ARM_SIDES = ("left", "right")
FLANGE = "flange"
NECK_FLANGE = "neck_flange"
# The link of an arm with the mass of its flange body, which a wrist sensor
# replaces, and the fixed joint of an arm's own wrist sensor, each with the
# arm's prefix, like left_arm_link7_removable_shell
REMOVABLE_SHELL = "link7_removable_shell"
INTEGRATED_FT_SENSOR = "link7_ft_sensor"
# The MJCF's names, as MuJoCo Menagerie's: the site at each flange that a tool
# attaches to (flange -> attachment_site), and the keyframe a model starts from
ATTACHMENT_SITE = "attachment_site"
MJCF_HOME_KEY = "home"

def wrist_sensor_mounts(robot, repo_dir=REPO_DIR):
    """The mounts of a wrist sensor on a robot, by the name of the arm: the
    flange of each arm whose removable shell its URDF has, with the arm's
    prefix, the flange's without "flange": flange -> "",
    left_arm_flange -> left_arm_. The name is "left" or
    "right" on a robot with two arms, else "arm"."""
    links, _ = _urdf_names(robot, repo_dir)
    mounts = {}
    for link in sorted(links):
        arm = link[:-len(REMOVABLE_SHELL)]
        if not link.endswith(REMOVABLE_SHELL) or arm + FLANGE not in links:
            continue
        side = arm[:-len(f"{ARM}_")] if arm.endswith(f"{ARM}_") else arm
        name = side.rstrip("_").rpartition("_")[2]
        mounts[name if name in ARM_SIDES else ARM] = Mount(arm + FLANGE, arm)
    return mounts


def gripper_mounts(robot, repo_dir=REPO_DIR):
    """The mounts of a gripper on a robot, by the name of the arm: the flange
    of each arm the robot's URDF has, with the gripper's prefix. A single arm's
    is flange, named "arm"; a robot with two arms has left_arm_flange and
    right_arm_flange, named "left" and "right"."""
    links, _ = _urdf_names(robot, repo_dir)
    if FLANGE in links:
        return {ARM: Mount(FLANGE, "gripper_")}
    mounts = {}
    for side in ARM_SIDES:
        frame = f"{side}_{ARM}_{FLANGE}"
        if frame in links:
            mounts[side] = Mount(frame, f"{side}_gripper_")
    return mounts


def neck_mounts(robot, repo_dir=REPO_DIR):
    """The mount of a head on a robot: its torso's neck, body_neck_flange, if
    the robot's URDF has one."""
    links, _ = _urdf_names(robot, repo_dir)
    frame = f"{BODY}_{NECK_FLANGE}"
    return {"neck": Mount(frame, "head_")} if frame in links else {}


# Which model of each kind fits which robot: model -> a function giving its
# mounts on a robot from the robot's URDF, as {arm: Mount}, none where it does
# not fit. Without an arm named, a model goes on every arm. Every head fits
# every neck: a second head needs a function that tells the necks apart.
GRIPPERS = {
    "grav": gripper_mounts,
}
HEADS = {
    "mico_head": neck_mounts,
}
WRIST_SENSORS = {
    "ft_sensor": wrist_sensor_mounts,
}
# The tables by kind, the folder each kind's models are in below urdf/, mjcf/
# and usd/: urdf/grippers/Grav.urdf, mjcf/heads/flexiv_mico_head/
KINDS = {"grippers": GRIPPERS, "heads": HEADS, "wrist_sensors": WRIST_SENSORS}
# The kinds that replace a part of the robot at their mount: the link of the
# robot with that part's mass, named after the mount's frame, which the robot
# with the model is written without
REPLACES = {"wrist_sensors": REMOVABLE_SHELL}
# The kinds whose model's root link merges into the mount's frame: the frame
# takes the root's name, with the mount's prefix, and the model's links and
# joints hang from it, so a link of the model named as the frame, like a wrist
# sensor's flange, takes the frame's place
MERGES = ("wrist_sensors",)

# How to get what a format's implementation needs
REQUIREMENTS = {
    "mjcf": "MuJoCo's Python bindings: pip install mujoco",
    "usd": "OpenUSD 24.03 or newer: run with Isaac Sim's Python, or pip install usd-core",
}


def asset_name(name):
    """The asset name of a product or file name: "MICO-Core" -> mico_core."""
    return re.sub(r"[ -]", "_", name.lower())


def kind_of(name):
    """The kind of a gripper or head, a key of KINDS; "" for a robot."""
    for kind, table in KINDS.items():
        if name in table:
            return kind
    return ""


def find_urdf(name, repo_dir=REPO_DIR):
    """The URDF of a robot, gripper or head by asset name, e.g.
    urdf/MICO-Core.urdf for mico_core, urdf/grippers/Grav.urdf for grav: the
    URDF folder names files by product name."""
    urdf_dir = os.path.join(repo_dir, "urdf", kind_of(name))
    if os.path.isdir(urdf_dir):
        for file in sorted(os.listdir(urdf_dir)):
            stem, ext = os.path.splitext(file)
            if ext == ".urdf" and asset_name(stem) == name:
                return os.path.join(urdf_dir, file)
    raise FileNotFoundError(f"No URDF of {name} in {urdf_dir}.")


class UrdfError(ValueError):
    """A URDF that is not valid XML."""


def _parse_urdf(name, repo_dir=REPO_DIR):
    """The root element of a robot's URDF. Raises UrdfError, naming the file,
    if it is not valid XML."""
    path = find_urdf(name, repo_dir)
    try:
        return ET.parse(path).getroot()
    except ET.ParseError as e:
        raise UrdfError(f"Cannot read {path}: {e}.") from e


def _urdf_names(name, repo_dir=REPO_DIR):
    """The names of the links and of the joints of a robot's URDF."""
    root = _parse_urdf(name, repo_dir)
    return ({link.get("name") for link in root.findall("link")},
            {joint.get("name") for joint in root.findall("joint")})


def _parent_links(name, repo_dir=REPO_DIR):
    """The links of a robot's URDF that other links hang from."""
    root = _parse_urdf(name, repo_dir)
    return {joint.find("parent").get("link") for joint in root.findall("joint")}


def robots(repo_dir=REPO_DIR):
    """The asset names of the robots of a repo, by their URDFs, without the
    robots these scripts wrote with a model, like Rizon-4-with-Grav.urdf."""
    urdf_dir = os.path.join(repo_dir, "urdf")
    names = []
    for file in sorted(os.listdir(urdf_dir)) if os.path.isdir(urdf_dir) else []:
        stem, ext = os.path.splitext(file)
        if ext == ".urdf" and "-with-" not in stem:
            names.append(asset_name(stem))
    return names


def _check_model(kind, model):
    """Raises ValueError if a model is not of a kind."""
    if model not in KINDS[kind]:
        raise ValueError(f"Unknown {kind[:-1].replace('_', ' ')} {model}; known: {', '.join(KINDS[kind])}.")


def fits(kind, model, repo_dir=REPO_DIR):
    """Which robots of a repo a model of a kind fits, and where: {robot:
    {mount name: Mount}}. A robot whose URDF is not valid XML fits nothing;
    adding a model to it says why. Raises ValueError for an unknown model."""
    _check_model(kind, model)
    found = {}
    for robot in robots(repo_dir):
        try:
            mounts = _mounts_on(kind, robot, model, repo_dir)
        except UrdfError:
            continue
        if mounts:
            found[robot] = mounts
    return found


def _misfit(kind, robot, model, fitting, repo_dir):
    """Why a model of a kind does not fit a robot."""
    if kind == "wrist_sensors":
        _, joints = _urdf_names(robot, repo_dir)
        own = sorted(joint for joint in joints if joint.endswith(INTEGRATED_FT_SENSOR))
        if own:
            return (f"{robot} has a wrist force-torque sensor of its own, at {', '.join(own)}; {model} is for "
                    f"arms without one: {', '.join(fitting)}.")
        return (f"{model} does not fit {robot}: no arm of it has a removable flange body ({REMOVABLE_SHELL}) for "
                f"the sensor to replace; it fits: {', '.join(fitting)}.")
    return f"{model} does not fit {robot}; it fits: {', '.join(fitting)}."


def model_path(fmt, name, repo_dir=REPO_DIR):
    """The model file of a robot, gripper or head in a format."""
    if fmt == "urdf":
        return find_urdf(name, repo_dir)
    folder = kind_of(name)
    if fmt == "mjcf":
        return os.path.join(repo_dir, "mjcf", folder, f"flexiv_{name}", f"flexiv_{name}.xml")
    return os.path.join(repo_dir, "usd", folder, name, f"{name}.usda")


def output_path(fmt, robot, model, output_dir=None, repo_dir=REPO_DIR):
    """Where a robot with a gripper or head is written, named after both, as
    the robot's own files are, in output_dir/<format folder> or next to the
    robot."""
    name = f"{robot}_with_{model}"
    if fmt == "urdf":
        # The URDF names by product: MICO-Core-with-MICO-Head
        stem = (os.path.splitext(os.path.basename(find_urdf(robot, repo_dir)))[0] + "-with-"
                + os.path.splitext(os.path.basename(find_urdf(model, repo_dir)))[0])
        rel = os.path.join("urdf", f"{stem}.urdf")
    elif fmt == "mjcf":
        rel = os.path.join("mjcf", f"flexiv_{name}", f"flexiv_{name}.xml")
    else:
        rel = os.path.join("usd", name, f"{name}.usda")
    return os.path.join(output_dir or repo_dir, rel)


def _mounts_on(kind, robot, model, repo_dir=REPO_DIR):
    """The mounts a model of a kind has on a robot, from the robot's URDF; none
    where it does not fit. Raises ValueError for an unknown model."""
    _check_model(kind, model)
    return KINDS[kind][model](robot, repo_dir)


def has_one_arm(kind, robot, model, repo_dir=REPO_DIR):
    """Whether a model of a kind fits a robot on a single arm, where --arm
    has no arm to pick. False for an unknown model, a robot without a readable
    URDF or one the model does not fit: adding the model says why."""
    try:
        return list(_mounts_on(kind, robot, model, repo_dir)) == [ARM]
    except (ValueError, FileNotFoundError):
        return False


def mounts_for(kind, robot, model, names=None, repo_dir=REPO_DIR):
    """The mounts of a model of a kind on a robot, all of them or those
    named. Raises ValueError if it does not fit the robot there, or a mount
    already carries a model."""
    # Which robots it fits only when it does not fit this one: that reads
    # every robot's URDF
    try:
        available = _mounts_on(kind, robot, model, repo_dir)
    except FileNotFoundError:
        raise ValueError(f"No robot {robot} in {os.path.join(repo_dir, 'urdf')}; {model} fits: "
                         f"{', '.join(fits(kind, model, repo_dir))}.") from None
    if not available:
        raise ValueError(_misfit(kind, robot, model, fits(kind, model, repo_dir), repo_dir))
    # A mount takes one model: without names, the free ones
    parents = _parent_links(robot, repo_dir)
    if names:
        unknown = [name for name in names if name not in available]
        if unknown:
            raise ValueError(f"{robot} has no {' or '.join(unknown)} for {model}; it has: {', '.join(available)}.")
        mounts = [available[name] for name in dict.fromkeys(names)]
    else:
        mounts = [mount for mount in available.values() if mount.frame not in parents] or list(available.values())
    taken = [mount.frame for mount in mounts if mount.frame in parents]
    if taken:
        raise ValueError(f"{robot} already has a model on {' and '.join(taken)}: add {model} to the robot "
                         "without it, or before it.")
    return mounts


def removed_links(kind, mounts):
    """The links of the robot that a model of a kind replaces at its mounts:
    for a wrist sensor, the removable shell of each arm, next to the arm's
    flange, its frame (flange -> link7_removable_shell,
    left_arm_flange -> left_arm_link7_removable_shell). None
    for the other kinds."""
    if kind not in REPLACES:
        return []
    links = []
    for frame, _ in mounts:
        if not frame.endswith(FLANGE):
            raise ValueError(f"A {kind[:-1].replace('_', ' ')} goes on a flange, not on {frame}.")
        links.append(frame[:-len(FLANGE)] + REPLACES[kind])
    return links


def models_for(kind, robot, repo_dir=REPO_DIR):
    """The models of a kind that fit a robot, in the table's order, from the
    robot's URDF, so a robot these scripts wrote with a model has them too;
    none for a robot without a URDF."""
    try:
        find_urdf(robot, repo_dir)
    except FileNotFoundError:
        return []
    return [model for model in KINDS[kind] if _mounts_on(kind, robot, model, repo_dir)]


def attach(kind, robot, model, formats=FORMATS, mount_names=None, output_dir=None, repo_dir=REPO_DIR):
    """Write the robot with the gripper or head of a kind in each format.
    Returns the paths written."""
    mounts = mounts_for(kind, robot, model, mount_names, repo_dir)
    removed = removed_links(kind, mounts)
    merge = kind in MERGES
    written = []
    for fmt in formats:
        robot_path = model_path(fmt, robot, repo_dir)
        accessory_path = model_path(fmt, model, repo_dir)
        for path in (robot_path, accessory_path):
            if not os.path.exists(path):
                raise FileNotFoundError(f"No {fmt.upper()} model at {path}.")
        out = output_path(fmt, robot, model, output_dir, repo_dir)
        # The implementation of the format, imported only when needed, so a
        # format needs only its own dependencies
        try:
            module = importlib.import_module(f"attach_{fmt}")
        except ImportError as e:
            raise ImportError(f"The {fmt.upper()} needs {REQUIREMENTS.get(fmt, 'more')} ({e}).") from e
        module.attach(robot_path, accessory_path, mounts, out, removed, merge)
        written.append(out)
    return written


def add_common_arguments(parser):
    """The options add_gripper.py, add_head.py and add_ft_sensor.py share."""
    parser.add_argument("--format", choices=FORMATS + ("all",), default="all",
                        help="the format to write (default: all)")
    parser.add_argument("-o", "--output-dir",
                        help="write into <dir>/urdf/, <dir>/mjcf/ and <dir>/usd/ instead of next to "
                             "the robot; the output references the robot's files, so keep them")
    parser.add_argument("--repo-dir", default=REPO_DIR,
                        help="the folder with usd/, mjcf/ and urdf/ (default: this repo)")
    parser.add_argument("--list", action="store_true", help="list the robots it adds to, and what fits each")


def list_fits(kind, repo_dir=REPO_DIR):
    """The robots a kind's models fit, each with what fits it, and where."""
    found = {}
    for model in KINDS[kind]:
        for robot, mounts in fits(kind, model, repo_dir).items():
            found.setdefault(robot, []).append(f"{model} ({', '.join(mounts)})")
    return "\n".join(f"{robot}: {', '.join(models)}" for robot, models in found.items())


def run(kind, args, model, mount_names=None):
    """Write what the command line asked for. Returns the exit status."""
    formats = FORMATS if args.format == "all" else (args.format,)
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    try:
        for path in attach(kind, args.robot, model, formats, mount_names,
                           args.output_dir and os.path.abspath(args.output_dir), os.path.abspath(args.repo_dir)):
            print(f"Wrote {os.path.relpath(path)}")
    except (ValueError, FileNotFoundError, ImportError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    return 0
