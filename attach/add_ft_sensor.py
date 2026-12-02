#!/usr/bin/env python3
"""Attach the FT Sensor, Flexiv's wrist force-torque sensor, to a Flexiv robot model, in every format.

The robots in this repo ship without an add-on wrist sensor. This script
writes a copy of a robot with the sensor on the flange of one of its arms, or
of each of them, from the root of this repo:

  python attach/add_ft_sensor.py rizon_4
  python attach/add_ft_sensor.py rizon_10 --format mjcf
  python attach/add_ft_sensor.py --list

The sensor replaces the arm's flange body: the robot with it has the sensor's
mass in place of the flange body's, which each arm the sensor fits has on a
link of its own, link7_removable_shell. It fits exactly the arms whose URDF
has that link; a robot with a wrist sensor of its own, like Rizon 4s, has none.
The sensor takes the names of an arm's own wrist sensor, link7_ft_sensor
among them, with the arm's prefix, and its flange takes the arm's flange's
place and name, so add_gripper.py then adds a gripper on the sensor:

  python attach/add_ft_sensor.py rizon_4
  python attach/add_gripper.py rizon_4_with_ft_sensor

The robot is named by its asset name, as usd/ names it (rizon_4, rizon_10).
The robot with the sensor is written next to the robot, named after both:
urdf/Rizon-4-with-FT-Sensor.urdf, mjcf/flexiv_rizon_4_with_ft_sensor/ and
usd/rizon_4_with_ft_sensor/. See attach/README.md.
"""

import argparse
import sys

import attach_common

KIND = "wrist_sensors"
SENSOR = "ft_sensor"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                     epilog="Run with --list for the robots the sensor fits.")
    parser.add_argument("robot", nargs="?", help="the robot's asset name, e.g. rizon_4")
    parser.add_argument("--arm", choices=attach_common.ARM_SIDES,
                        help="the arm of a robot with two to attach it to (default: every arm)")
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
            fits = attach_common.wrist_sensor_mounts(args.robot, args.repo_dir)
        except FileNotFoundError:
            fits = {}
        if list(fits) == [attach_common.ARM]:
            parser.error(f"{args.robot} has one arm: leave out --arm")
        mount_names = [args.arm]
    return attach_common.run(KIND, args, SENSOR, mount_names)


if __name__ == "__main__":
    sys.exit(main())
