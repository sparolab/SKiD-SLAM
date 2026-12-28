"""Teammate crop of a robot's planner map input (SKID_MASK_TEAMMATES); no ROS needed.

A robot's LiDAR sees its teammates. Voxblox keeps a teammate's body as occupied voxels where it stood; when the robot
later stands in or next to them, gbplanner finds its own start box not clear and plans nothing (2FQ3AA, robot2,
376-506 s). The crop drops the points of a scan that lie inside a body volume around each teammate, before voxblox.

It acts only while a teammate's pose is known in the own frame, i.e. from the join on (/<robot>/gbplanner/coop/mate,
coop_view). Before the join nothing is cropped; bodies seen before the join stay in the map.

Body volume of a teammate (yaw is not sent, so a vertical cylinder around its odometry/LiDAR position p):
  radius  = half the body diagonal + margin + speed x age      (age = |scan stamp - pose stamp|)
  z range = ground robot: from p.z - lidar_height + floor_clearance (its floor stays) to p.z + top_above_lidar
            drone:        p.z +- (half_height + margin)
A pose older than max_age_s (see DEFAULT_MAX_AGE_S) is not used: that teammate is not cropped.
"""
import math

import numpy as np

# Body sizes (m). Sources: skid_hardware/config/navigation/<platform>.yaml vehicleLength/Width (ground robots, the
# footprint the local planner uses), robot_height in config/gbplanner/<platform>/*/gbplanner_config.yaml (LiDAR above
# ground); drone: urdf/drone.urdf.xacro rotor guard radius 0.40, half-height 0.27 of the flight-backend envelope that
# holds both Mid-360 (config/gbplanner/drone/gbplanner3/gbplanner_config.yaml).
BODIES = {
    'scout':    dict(length=0.925, width=0.70, lidar_height=0.75, top_above_lidar=0.15),
    'anymal_c': dict(length=1.30, width=0.90, lidar_height=0.88, top_above_lidar=0.15),
    # ANYmal D (SKID_R<n>_ROBOT): skid_hardware/config/anymal_d/geometry.yaml, LiDAR height measured walking under its policy
    'anymal_d': dict(length=1.25, width=0.90, lidar_height=1.04, top_above_lidar=0.15),
    'husky':    dict(length=0.9874, width=0.6851, lidar_height=0.62, top_above_lidar=0.15),
    'drone':    dict(radius=0.40, half_height=0.27),
    # HERCULES simulator (exploration/envs/hercules/ros1/README.md, robot table)
    'hercules_husky': dict(length=0.99, width=0.67, lidar_height=0.574, top_above_lidar=0.15),
    'hercules_go2':   dict(length=0.70, width=0.31, lidar_height=0.467, top_above_lidar=0.15),
}
# The own planner box (RobotParams size + size_extension, centred on the odometry position lowered by
# robot_height - max_ground_height for a ground robot): the box gbplanner tests for "Starting position is not clear".
OWN_BOX = {
    'scout':    dict(size=(1.13, 1.13, 0.40), dz=0.75 - 0.6),
    'anymal_c': dict(size=(1.50, 1.50, 0.40), dz=0.88 - 0.6),
    'anymal_d': dict(size=(1.50, 1.50, 0.40), dz=0.88 - 0.6),    # the planner's box is the ANYmal C's
    'husky':    dict(size=(1.19, 1.19, 0.40), dz=0.62 - 0.6),
    'drone':    dict(size=(1.30, 1.30, 0.74), dz=0.0),
    'hercules_husky': dict(size=(1.19, 1.19, 0.40), dz=0.574 - 0.6),
    'hercules_go2':   dict(size=(0.90, 0.90, 0.40), dz=0.467 - 0.6),
}


def check_platform(platform):
    """The platform itself; ValueError when its body is not listed (another robot's size is never used instead)."""
    if platform not in BODIES or platform not in OWN_BOX:
        raise ValueError('teammate crop: no body dimensions for platform %r (known: %s)' % (platform, ', '.join(sorted(BODIES))))
    return platform


def platform_of(robot, environ):
    """A robot's platform from SKID_R<n>_PLATFORM. Unset: robots 1-3 are Scouts, as the launch files take it; for any
    other robot it is an error."""
    number = robot.replace('robot', '')
    platform = environ.get('SKID_R%s_PLATFORM' % number) or ('scout' if number in ('1', '2', '3') else None)
    if platform is None:
        raise ValueError('teammate crop: SKID_R%s_PLATFORM is not set (%s)' % (number, robot))
    if platform == 'anymal_c':     # which ANYmal: SKID_R<n>_ROBOT (robot.launch)
        platform = environ.get('SKID_R%s_ROBOT' % number) or platform
    return check_platform(platform)


MARGIN_M = 0.3            # one 0.2 m voxblox voxel + ~0.1 m pose / merge error
LOW_MARGIN_M = 0.5        # whole: slope under the body and the height error of a merge
FLOOR_CLEARANCE_M = 0.1   # points this close to a ground teammate's floor are kept (its floor stays known)
# The teammate pose comes every 2 s (gbplanner coop_period_s, /<mate>/gbplanner/coop/self over the link): one period
# plus 1 s for link delay and scan timing. An older pose means a lost announcement; the teammate may be anywhere.
DEFAULT_MAX_AGE_S = 3.0


class Mate:
    __slots__ = ('platform', 'xyz', 'speed', 'stamp')

    def __init__(self, platform):
        self.platform = platform
        self.xyz = None
        self.speed = 0.0
        self.stamp = None


def volume(platform, xyz, speed, age, whole=False):
    """(cx, cy, radius, z_low, z_high) of a teammate's body volume. whole: a ground robot down to below its floor. A
    height map keeps feet and wheels as steps; the floor under a teammate can be measured again once it has left."""
    b = BODIES[check_platform(platform)]
    grow = MARGIN_M + max(0.0, speed) * abs(age)
    if 'radius' in b:
        r = b['radius'] + grow
        h = b['half_height'] + MARGIN_M
        return xyz[0], xyz[1], r, xyz[2] - h, xyz[2] + h
    r = 0.5 * math.hypot(b['length'], b['width']) + grow
    low = -LOW_MARGIN_M if whole else FLOOR_CLEARANCE_M
    return (xyz[0], xyz[1], r, xyz[2] - b['lidar_height'] + low,
            xyz[2] + b['top_above_lidar'] + MARGIN_M)


def inside(points, vol):
    cx, cy, r, lo, hi = vol
    dx, dy = points[:, 0] - cx, points[:, 1] - cy
    return (dx * dx + dy * dy <= r * r) & (points[:, 2] >= lo) & (points[:, 2] <= hi)


def in_own_box(points, platform, own_xyz):
    o = OWN_BOX[check_platform(platform)]
    sx, sy, sz = o['size']
    c = (own_xyz[0], own_xyz[1], own_xyz[2] - o['dz'])
    return ((np.abs(points[:, 0] - c[0]) <= sx / 2) & (np.abs(points[:, 1] - c[1]) <= sy / 2) &
            (np.abs(points[:, 2] - c[2]) <= sz / 2))


class Crop:
    """Teammate poses (own frame) and the keep mask of one scan (points in the own frame)."""

    def __init__(self, mates, max_age_s=DEFAULT_MAX_AGE_S, whole=False):
        self.mates = {m: Mate(p) for m, p in mates.items()}
        self.max_age_s = max_age_s
        self.whole = whole

    def on_mate(self, mate, xyz, speed, stamp, platform=None):
        """A teammate's pose in the own frame; an unknown teammate is added when its platform is given."""
        m = self.mates.get(mate)
        if m is None:
            if platform is None:
                return
            m = self.mates[mate] = Mate(platform)
        m.xyz, m.speed, m.stamp = tuple(float(v) for v in xyz[:3]), float(speed), float(stamp)

    def volumes(self, stamp):
        out = {}
        for name, m in self.mates.items():
            if m.stamp is None:
                continue
            age = stamp - m.stamp
            if abs(age) > self.max_age_s:
                continue
            out[name] = volume(m.platform, m.xyz, m.speed, age, self.whole)
        return out

    def keep(self, points, stamp):
        """(keep mask, {mate: points removed}) for N x 3 points in the own frame at time stamp."""
        keep = np.ones(len(points), dtype=bool)
        removed = {}
        for name, vol in self.volumes(stamp).items():
            hit = inside(points, vol) & keep
            n = int(hit.sum())
            if n:
                removed[name] = n
                keep &= ~hit
        return keep, removed
