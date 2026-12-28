"""The decisions of the drone's planner bridge (scripts/planner/gbplanner_aerial_bridge.py) that need no ROS and no state of the bridge:
how high the ground can still be measured from, when the last measured ground says nothing about a goal, the yaw of a
quaternion."""
import math


def measurable_agl(sensor_below_body, fit_radius, ground_resolution, blind_half_angle_deg):
    """Highest body AGL at which the backend can still fit the ground from the lower LiDAR's present scan: its blind
    ground disk ((AGL - sensor_below_body) tan(blind half angle)) leaves a ring of half a ground cell inside the
    largest fit radius. Defaults 0.20 m, 3.0 m, 0.6 m, 37.8 deg: 3.68 m (see AerialBridge, ground_cap)."""
    return sensor_below_body + (fit_radius - 0.5 * ground_resolution) / math.tan(math.radians(blind_half_angle_deg))


def last_ground_stale(age_s, distance_m, max_age_s, max_distance_m):
    """SKID_DRONE_GROUND_CAP_STALE: the ground last measured under the body says nothing about the ground under a
    goal: it was measured more than max_age_s ago, or more than max_distance_m (horizontally) from the goal."""
    return age_s is None or distance_m is None or age_s > max_age_s or distance_m > max_distance_m


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
