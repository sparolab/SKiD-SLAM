#!/usr/bin/env python3
"""launch-prefix for one HEHA node of one HEHA instance: set its private parameters, then run it.

Several HEHA instances run side by side when the robots' relative poses are unknown (one per robot
until Commerge aligns it, plus the team instance). Each instance plans in its own frame:
  --robots a,b          robots of this instance (overrides the config's robots list)
  --origin x y z yaw    pose of the instance frame in the world, used only to express the
                        environment box (the config's mapping bounds, world frame) in that frame
The environment box is the exploration area, a known input in HEHA's own setups. Nothing else of the
world pose reaches HEHA. The box is widened by MARGIN on every side when it is re-expressed, unless the
file names another margin (mapping_node, skid_instance_margin).

heha_instance.py --check FILE [YAW ..]: no node; counts the cells of the file's box as an instance whose frame has
that yaw gets it (no yaw: the box as it is) and fails above MAX_CELLS (run_scene.sh, before anything starts).
"""
import argparse
import math
import os
import sys

import yaml

MARGIN = 2.0
# HEHA's map message holds 1 byte per cell and 5 more per occupied cell; roscpp refuses a message over 1e9 bytes.
MAX_CELLS = 1e9 / 6


def read_box(path):
    """(the file's box: min and max in one list, the margin on each side of a re-expressed box, the cell)"""
    with open(path) as f:
        node = yaml.safe_load(f)['mapping_node']['ros__parameters']
    return (node['bounds']['min'] + node['bounds']['max'], float(node.get('skid_instance_margin', MARGIN)),
            float(node['resolution']))


def cells(path, yaw=None):
    """Cells of HEHA's map (mapping.cpp: every axis rounded to whole cells)."""
    box, margin, size = read_box(path)
    low, high = (box[:3], box[3:]) if yaw is None else bounds_in((0.0, 0.0, 0.0, yaw), box, margin)
    n = 1
    for a, b in zip(low, high):
        n *= round((b - a) / size)
    return n


def check(path, yaws):
    most = max(cells(path, yaw) for yaw in (yaws or [None]))
    if most <= MAX_CELLS:
        return 0
    print("%s: HEHA's box has %.1f million cells, more than the %.1f million its map message can always carry"
          % (path, most / 1e6, MAX_CELLS / 1e6), file=sys.stderr)
    return 1


def bounds_in(origin, world, margin=MARGIN):
    """Axis-aligned box, in the frame at origin, around the world box."""
    ox, oy, oz, yaw = origin
    lx, ly, lz, hx, hy, hz = world
    c, s = math.cos(yaw), math.sin(yaw)
    cx, cy = (lx + hx) / 2 - ox, (ly + hy) / 2 - oy
    ex, ey = (hx - lx) / 2, (hy - ly) / 2
    x, y = c * cx + s * cy, -s * cx + c * cy
    rx, ry = abs(c) * ex + abs(s) * ey, abs(s) * ex + abs(c) * ey
    return ([x - rx - margin, y - ry - margin, lz - oz - margin],
            [x + rx + margin, y + ry + margin, hz - oz + margin])


def main():
    if sys.argv[1:2] == ['--check']:
        return check(sys.argv[2], [float(v) for v in sys.argv[3:]])
    import rosgraph
    parser = argparse.ArgumentParser()
    parser.add_argument('--robots', default='')
    parser.add_argument('--origin', nargs=4, type=float)
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    # ROS 1 passes the node name as __name:=, ROS 2 as -r __node:=
    name = next(a.split(':=', 1)[1] for a in args.command if a.startswith(('__name:=', '__node:=')))
    ns = next((a.split(':=', 1)[1] for a in args.command if a.startswith('__ns:=')),
              os.environ.get('ROS_NAMESPACE', '/')).rstrip('/')
    node = ns + '/' + name
    master = rosgraph.Master(node)
    if args.robots:
        master.setParam(node + '/robots', args.robots.split(','))
    if args.origin:
        box, margin, _ = read_box(master.getParam(node + '/params_file'))
        low, high = bounds_in(args.origin, box, margin)
        master.setParam(node + '/bounds/min', low)
        master.setParam(node + '/bounds/max', high)
    os.execvp(args.command[0], args.command)


if __name__ == '__main__':
    sys.exit(main())
