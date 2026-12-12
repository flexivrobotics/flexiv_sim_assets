#!/usr/bin/env python3
"""Add its head to a Flexiv robot model with a torso, in every format.

The robots in this repo ship without a head. This script writes a copy of a
robot with the head that fits its neck, from the root of this repo:

  python attach/add_head.py mico_core
  python attach/add_head.py mico_plus --format usd
  python attach/add_head.py --list

The robot is named by its asset name, as usd/ names it (mico_core, mico_plus).
Each robot takes at most one kind of head, which the script picks. The robot
with the head is written next to the robot, named after both:
urdf/MICO-Core-with-MICO-Head.urdf, mjcf/flexiv_mico_core_with_mico_head/ and
usd/mico_core_with_mico_head/. See attach/README.md.
"""

import argparse
import sys

import attach_common

KIND = "heads"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                     epilog="Run with --list for the robots and the head that fits each.")
    parser.add_argument("robot", nargs="?", help="the robot's asset name, e.g. mico_core")
    attach_common.add_common_arguments(parser)
    args = parser.parse_args(argv)

    if args.list:
        print(attach_common.list_fits(KIND, args.repo_dir))
        return 0
    if not args.robot:
        parser.error("give a robot, or --list")
    try:
        heads = attach_common.models_for(KIND, args.robot, args.repo_dir)
    except ValueError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    if not heads:
        fits = sorted({robot for head in attach_common.HEADS
                       for robot in attach_common.fits(KIND, head, args.repo_dir)})
        print(f"error: no head fits {args.robot}; a head fits: {', '.join(fits)}.", file=sys.stderr)
        return 1
    return attach_common.run(KIND, args, heads[0])


if __name__ == "__main__":
    sys.exit(main())
