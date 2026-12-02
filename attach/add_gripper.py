#!/usr/bin/env python3
"""Add a gripper, like the Grav, to a Flexiv robot model, in every format.

The robots in this repo ship without a gripper. This script writes a copy of a
robot with a gripper on one of its arms, or on each of them, from the root of
this repo:

  python attach/add_gripper.py rizon_4
  python attach/add_gripper.py mico_core --arm left --format mjcf
  python attach/add_gripper.py --list

The robot is named by its asset name, as usd/ names it (rizon_4, mico_core).
The robot with the gripper is written next to the robot, named after both:
urdf/Rizon-4-with-Grav.urdf, mjcf/flexiv_rizon_4_with_grav/ and
usd/rizon_4_with_grav/. See attach/README.md.
"""

import argparse
import sys

import attach_common

KIND = "grippers"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                     epilog="Run with --list for the robots and the grippers that fit them.")
    parser.add_argument("robot", nargs="?", help="the robot's asset name, e.g. rizon_4")
    parser.add_argument("--gripper", default="grav",
                        help=f"the gripper's asset name, of {', '.join(attach_common.GRIPPERS)} (default: grav)")
    parser.add_argument("--arm", choices=attach_common.ARM_SIDES,
                        help="the arm of a robot with two to add it to (default: every arm)")
    attach_common.add_common_arguments(parser)
    args = parser.parse_args(argv)

    if args.list:
        print(attach_common.list_fits(KIND, args.repo_dir))
        return 0
    if not args.robot:
        parser.error("give a robot, or --list")
    mount_names = None
    if args.arm:
        try:
            fits = attach_common.gripper_mounts(args.robot, args.repo_dir)
        except FileNotFoundError:
            fits = {}
        if list(fits) == [attach_common.ARM]:
            parser.error(f"{args.robot} has one arm: leave out --arm")
        mount_names = [args.arm]
    return attach_common.run(KIND, args, args.gripper, mount_names)


if __name__ == "__main__":
    sys.exit(main())
