#!/usr/bin/env python3
"""When a TARE-family planner says its exploration is over, and how far the robot had driven by then (one node per
robot that TARE or M-TARE plans). Nothing is decided here and nothing is sent to a planner.

~finish: the planner's own std_msgs/Bool (upstream: "exploration_finish", true once it holds no exploring cell and
  its local coverage is complete). ~odometry: the robot's own odometry; the distance is the length of its track,
  counted in steps of 0.05 m and more so that a standing robot adds nothing.
Each change of the flag is written to <log_dir>/<robot>_exploration_end.jsonl and printed, e.g.
  robot1 tare upstream: exploration completed at t = 412.0 s (405.0 s after its first odometry), 231.5 m driven
~relayed_waypoint: the robot's waypoint AFTER the environment's frame relay (/<robot>/way_point_raw), i.e. what its navigation
  is given. The first one is written (event "waypoint"); a run whose file has none had a planner whose waypoints did
  not reach the robot (a frame name the relay refuses, a topic that is not connected).
The first line of the file is the start (the first odometry). A robot whose file has no "completed" line never said
its exploration was over.

A second file, <log_dir>/<robot>_lookahead.jsonl, once a second at most (nothing is printed): the planner's lookahead
  point (~lookahead, the first point of its cloud), its own waypoint before any relay (~planner_waypoint) and the
  robot's position as the planner has it (~planner_odometry), all in the planner's frame, with the two distances from
  the robot. With kExtendWayPoint the waypoint is the lookahead point pushed out along the line from the robot;
  without it the two are the same point. A file without lines: one of the three never came.

A third file, <log_dir>/<robot>_planner_cycle.jsonl, once a second (nothing is printed): how many points the planner's
  own display messages held when each last came, and how old that message was then. ~uncovered and ~uncovered_frontier:
  the surface points and the frontier points it holds as not covered. ~selected_viewpoints: its selected-viewpoint
  cloud (the viewpoints of its local path, the robot's own among them). ~cells_on_route: the cells its global route
  visits (a Marker; for a route without a cell the planner sends one that deletes the display: 0). The planner's
  cycle is 1 s: an age well above that says the planner sent none in that cycle (upstream TARE sends nothing in a
  cycle without a candidate viewpoint, and no uncovered points once its exploration is over). Upstream TARE says
  its exploration is over in a cycle that has no cell to explore and selects no viewpoint; these lines show how
  near a cycle was to that. Nothing reads the file.
  The same file gets one line for the first registered scan and one for the first terrain map on the planner's own
  input topics (~first_registered_scan, ~first_terrain_map): {"t", "first", "stamp", "points"}. The recorder stops
  listening to each after that message: upstream's 5 s count from the planner's first odometry, and these two lines
  say what of its other inputs had begun by then.
"""
import json
import math

STEP_M = 0.05


class EndLog:
    """The record without ROS: feed it positions and flags with their times; it returns the events to write."""

    def __init__(self):
        self.t0 = None
        self.last = None
        self.distance = 0.0
        self.finished = None
        self.first_waypoint = None      # time of the first waypoint; False once written

    def position(self, t, xyz):
        events = []
        if self.t0 is None:
            self.t0, self.last = t, xyz
            events.append({'t': t, 'event': 'start', 'distance_m': 0.0})
            if self.first_waypoint:     # one that came before the first odometry
                events += self.waypoint(self.first_waypoint, again=True)
        else:
            step = math.dist(xyz, self.last)
            if step >= STEP_M:
                self.distance += step
                self.last = xyz
        return events

    def waypoint(self, t, again=False):
        if self.first_waypoint is False or (self.first_waypoint is not None and not again):
            return []
        if self.t0 is None:                      # nothing is written before the first odometry
            self.first_waypoint = t
            return []
        self.first_waypoint = False
        return [{'t': t, 'event': 'waypoint', 'since_start_s': round(t - self.t0, 3), 'distance_m': round(self.distance, 2)}]

    def flag(self, t, finished):
        if self.t0 is None:                      # nothing is written before the first odometry
            return []
        before, self.finished = self.finished, finished
        if finished == before or (before is None and not finished):
            return []
        return [{'t': t, 'event': 'completed' if finished else 'open_again', 'since_start_s': round(t - self.t0, 3),
                 'distance_m': round(self.distance, 2)}]


class Lookahead:
    """The second record without ROS: the latest of the three, one line a second at most once all three are known."""

    def __init__(self, period_s=1.0):
        self.period, self.at = float(period_s), None
        self.robot = self.point = self.way = None

    def position(self, xy):
        self.robot = tuple(xy[:2])

    def waypoint(self, xy):
        self.way = tuple(xy[:2])

    def lookahead(self, t, xy):
        """A lookahead point at time t. Returns the line to write, or None."""
        self.point = tuple(xy[:2])
        if self.robot is None or self.way is None or (self.at is not None and 0.0 <= t - self.at < self.period):
            return None
        self.at = t
        return {'t': round(t, 3), 'robot': [round(v, 2) for v in self.robot], 'lookahead': [round(v, 2) for v in self.point],
                'waypoint': [round(v, 2) for v in self.way], 'robot_to_lookahead_m': round(math.dist(self.robot, self.point), 2),
                'robot_to_waypoint_m': round(math.dist(self.robot, self.way), 2)}


CYCLE = ('uncovered_points', 'uncovered_frontier_points', 'selected_viewpoint_points', 'cells_on_route')


class Cycle:
    """The third record without ROS: the size of each of the planner's messages when it last came."""

    def __init__(self, names=CYCLE):
        self.names, self.n, self.seen = tuple(names), {}, {}

    def count(self, name, t, n):
        self.n[name], self.seen[name] = int(n), t

    def line(self, t):
        """The line for time t: each size with the age of its message (both None for one that never came). None
        before the first message."""
        if not self.seen:
            return None
        e = {'t': round(t, 3)}
        for name in self.names:
            e[name] = self.n.get(name)
            e[name + '_age_s'] = round(t - self.seen[name], 2) if name in self.seen else None
        return e


FIRSTS = ('registered_scan', 'terrain_map')


class Firsts:
    """Without ROS: the first message of each of the planner's inputs, once."""

    def __init__(self):
        self.seen = set()

    def first(self, name, t, stamp, points):
        """A message of input name at time t. Returns the line to write for the first one, None after it."""
        if name in self.seen:
            return None
        self.seen.add(name)
        return {'t': round(t, 3), 'first': name, 'stamp': round(stamp, 3), 'points': int(points)}


def line(robot, planner, e):
    if e['event'] == 'start':
        return '%s %s: exploration end log started at t = %.1f s' % (robot, planner, e['t'])
    if e['event'] == 'waypoint':
        return '%s %s: first waypoint after the frame relay at t = %.1f s' % (robot, planner, e['t'])
    what = 'exploration completed' if e['event'] == 'completed' else 'exploration open again'
    return '%s %s: %s at t = %.1f s (%.1f s after its first odometry), %.1f m driven' % (
        robot, planner, what, e['t'], e['since_start_s'], e['distance_m'])


def main():
    import rospy
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PointStamped
    from sensor_msgs import point_cloud2
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Bool
    from visualization_msgs.msg import Marker

    rospy.init_node('exploration_end')
    robot, planner = rospy.get_param('~robot'), rospy.get_param('~planner')
    path = '%s/%s_exploration_end.jsonl' % (rospy.get_param('~log_dir'), robot)
    log = EndLog()
    out = open(path, 'a', buffering=1)

    def write(events):
        for e in events:
            out.write(json.dumps(dict(e, robot=robot, planner=planner)) + '\n')
            rospy.loginfo(line(robot, planner, e))

    def odometry(m):
        p = m.pose.pose.position
        write(log.position(m.header.stamp.to_sec(), (p.x, p.y, p.z)))

    rospy.Subscriber('~odometry', Odometry, odometry, queue_size=50)
    rospy.Subscriber('~relayed_waypoint', PointStamped, lambda m: write(log.waypoint(rospy.Time.now().to_sec())), queue_size=10)
    rospy.Subscriber('~finish', Bool, lambda m: write(log.flag(rospy.Time.now().to_sec(), bool(m.data))), queue_size=10)

    look = Lookahead()
    look_out = open('%s/%s_lookahead.jsonl' % (rospy.get_param('~log_dir'), robot), 'a', buffering=1)

    def lookahead(cloud):
        for p in point_cloud2.read_points(cloud, field_names=('x', 'y'), skip_nans=True):
            e = look.lookahead(rospy.Time.now().to_sec(), (p[0], p[1]))
            if e:
                look_out.write(json.dumps(dict(e, planner=planner)) + '\n')
            break

    rospy.Subscriber('~planner_odometry', Odometry, lambda m: look.position((m.pose.pose.position.x, m.pose.pose.position.y)), queue_size=5)
    rospy.Subscriber('~planner_waypoint', PointStamped, lambda m: look.waypoint((m.point.x, m.point.y)), queue_size=5)
    rospy.Subscriber('~lookahead', PointCloud2, lookahead, queue_size=2)

    cycle = Cycle()
    cycle_out = open('%s/%s_planner_cycle.jsonl' % (rospy.get_param('~log_dir'), robot), 'a', buffering=1)

    def cloud_size(name):
        return lambda m: cycle.count(name, rospy.Time.now().to_sec(), m.width * m.height)

    rospy.Subscriber('~uncovered', PointCloud2, cloud_size('uncovered_points'), queue_size=2)
    rospy.Subscriber('~uncovered_frontier', PointCloud2, cloud_size('uncovered_frontier_points'), queue_size=2)
    rospy.Subscriber('~selected_viewpoints', PointCloud2, cloud_size('selected_viewpoint_points'), queue_size=2)
    rospy.Subscriber('~cells_on_route', Marker,
                     lambda m: cycle.count('cells_on_route', rospy.Time.now().to_sec(),
                                           0 if m.action == Marker.DELETE else len(m.points)), queue_size=2)

    def tick(_event):
        e = cycle.line(rospy.Time.now().to_sec())
        if e:
            cycle_out.write(json.dumps(dict(e, planner=planner)) + '\n')

    firsts, first_subs = Firsts(), {}

    def first(name):
        def got(m):
            e = firsts.first(name, rospy.Time.now().to_sec(), m.header.stamp.to_sec(), m.width * m.height)
            if e:
                cycle_out.write(json.dumps(dict(e, planner=planner)) + '\n')
            if name in first_subs:              # one message is all that is read: no listener stays on the scans
                first_subs.pop(name).unregister()
        return got

    for name in FIRSTS:
        first_subs[name] = rospy.Subscriber('~first_' + name, PointCloud2, first(name), queue_size=1)

    rospy.Timer(rospy.Duration(1.0), tick)
    rospy.spin()


if __name__ == '__main__':
    main()
