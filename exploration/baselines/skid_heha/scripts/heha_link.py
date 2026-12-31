"""Names and topics of HEHA's team messages on the link (SKID_HEHA_LINK), without ROS.

HEHA is one central planner. Here it runs on one robot, the server (SKID_HEHA_SERVER). Every other HEHA robot sends
it its odometry and scans in the team frame and gets its waypoints back. All of it goes through the link's topics

    outbox    /<a>/skid/out/<name>
    delivered /<b>/skid/link/<a>/<name>

with directed names only (delivered to the robot in the name):
    heha_odom_to_<b>   nav_msgs/Odometry: the sender's sensor pose in the team frame. To the server (HEHA's input) and
                       to every other robot of the run that masks teammates out of its scans (heha_robot_bridge.py)
    heha_scan_to_<b>   sensor_msgs/PointCloud2: a scan in the team frame, to the server only
    heha_wp_to_<b>     geometry_msgs/PointStamped: HEHA's waypoint of robot b, from the server only
SKID_HEHA_LINK=relay: skid_link_relay carries them (SKID_RELAY_EXTRA_DIRECTED), under the link rule of the run.
SKID_HEHA_LINK=ideal: heha_team_link.py delivers every message at once (HEHA's own assumption) and logs it.
The server robot's own data does not cross a link: its bridge talks to the team HEHA's topics directly.
"""
ODOM = 'heha_odom_to_'
SCAN = 'heha_scan_to_'
WAYPOINT = 'heha_wp_to_'
PREFIXES = (ODOM, SCAN, WAYPOINT)


def outbox(src, name):
    return '/%s/skid/out/%s' % (src, name)


def inbox(dst, src, name):
    return '/%s/skid/link/%s/%s' % (dst, src, name)


def parking(low, sensor_height):
    """The place a robot has for the team HEHA until it is aligned with the server: in the margin of the team map (low:
    the lower corner of its box), outside the environment box, so nothing there is a frontier or can be reached."""
    return [low[0] + 1.0, low[1] + 1.0, low[2] + 1.0 + sensor_height]


def names(value):
    """Robot names of a comma separated list, in order, without empty entries."""
    return [r for r in str(value or '').split(',') if r]


def check(members, server, beacons=()):
    """The team's lists as they are used below; raises ValueError on a team the link cannot serve."""
    members, beacons = list(members), list(beacons)
    if len(set(members)) != len(members) or len(set(beacons)) != len(beacons):
        raise ValueError('heha link: a robot is named twice')
    if server not in members:
        raise ValueError('heha link: the server %r is not a HEHA robot (%s)' % (server, ','.join(members)))
    if set(members) & set(beacons):
        raise ValueError('heha link: a robot is both a HEHA robot and a beacon')
    return members, beacons


def odometry_outboxes(robot, members, server, beacons=(), mask=True):
    """Where robot's bridge publishes its team-frame odometry: {destination robot: outbox topic}.
    To the server (not from the server itself: direct) and, with mask, to every other robot that masks teammates:
    the HEHA robots. A beacon (a robot HEHA does not plan, e.g. the drone) sends to the HEHA robots only."""
    members, beacons = check(members, server, beacons)
    if robot not in members and robot not in beacons:
        raise ValueError('heha link: %r is neither a HEHA robot nor a beacon' % robot)
    out = {}
    for mate in members:
        if mate == robot:
            continue
        if mask or (mate == server and robot in members):
            out[mate] = outbox(robot, ODOM + mate)
    return out


def member_topics(robot, members, server):
    """Team-instance topics of a HEHA robot's bridge. The server's are HEHA's own (None here: use the prefix)."""
    members, _ = check(members, server)
    if robot not in members:
        raise ValueError('heha link: %r is not a HEHA robot' % robot)
    if robot == server:
        return {'scan': None, 'waypoint': None}
    return {'scan': outbox(robot, SCAN + server), 'waypoint': inbox(robot, server, WAYPOINT + robot)}


def mate_odometry_inboxes(robot, members, server, beacons=()):
    """Where robot's bridge reads the teammates' team-frame poses for the mask: {teammate: delivered topic}."""
    members, beacons = check(members, server, beacons)
    if robot not in members:
        return {}
    return {mate: inbox(robot, mate, ODOM + robot) for mate in members + beacons if mate != robot}


def server_adapters(prefix, members, server):
    """What the server side copies between the link and the team HEHA (prefix, e.g. /heha):
    [(kind, from topic, to topic)], kind odom | scan | waypoint."""
    members, _ = check(members, server)
    out = []
    for r in members:
        if r == server:
            continue
        out.append(('odom', inbox(server, r, ODOM + server), '%s/%s/state_estimation' % (prefix, r)))
        out.append(('scan', inbox(server, r, SCAN + server), '%s/%s/registered_scan' % (prefix, r)))
        out.append(('waypoint', '%s/%s/way_point' % (prefix, r), outbox(server, WAYPOINT + r)))
    return out


def routes(members, server, beacons=(), mask=True):
    """Every HEHA message that crosses a link: [(kind, src, dst, name)]. heha_team_link.py delivers exactly these
    with SKID_HEHA_LINK=ideal; with relay they are a subset of skid_link_relay's routes for PREFIXES."""
    members, beacons = check(members, server, beacons)
    out = []
    for a in members + beacons:
        for b in sorted(odometry_outboxes(a, members, server, beacons, mask)):
            out.append(('odom', a, b, ODOM + b))
    for a in members:
        if a != server:
            out.append(('scan', a, server, SCAN + server))
            out.append(('waypoint', server, a, WAYPOINT + a))
    return out


class Newest:
    """Keeps a robot on HEHA's newest waypoint: a waypoint stamped earlier than one already taken is not used.
    After an interruption the link delivers what it held; whatever the order, an older goal never replaces a newer."""

    def __init__(self):
        self.stamp = None

    def take(self, stamp):
        """stamp in s. True when the waypoint is to be used."""
        if self.stamp is not None and stamp < self.stamp:
            return False
        self.stamp = stamp
        return True
