#!/usr/bin/env python3
"""One robot of the M-TARE baseline: stands between the robot's own frame and the frame the team's planners share.

M-TARE assumes one world frame for all robots. Here every robot estimates in its own frame, which starts at the pose
the simulator spawned it at. The shared frame is the scene's in x, y and heading: a point of the own frame is turned
by the spawn yaw and moved by the spawn position (x, y), fixed for the run. In a scene with a fence they are read from
the parameters of this robot's scene_fence node (spawn_x, spawn_y, spawn_yaw: the scene's launch file sets them); in a
scene without one from ~start_pose, the run's own start-pose settings of this robot.

Height: a robot's odometry starts with its LiDAR at z = the LiDAR's height above the model origin (~sensor_above_origin),
and the LiDAR of the standing robot is ~sensor_above_ground above the ground, both from the robot's model. With the height
of the ground under the robot's start point in the scene (~start_ground, scene data): shared z = own z -
sensor_above_origin + sensor_above_ground + that height, the scene's own z. A scene without such heights: the ground under
the start points is taken as level and as z = 0 (Campus: 0.03 m apart). The scene's
spawn heights are not used: a robot may be dropped from above where it comes to rest (the Scout on Campus by 0.5 m).

No ground truth and no result of the map merge is read.

In   ~odometry_in (nav_msgs/Odometry), ~scan_in, ~terrain_in, ~terrain_ext_in (sensor_msgs/PointCloud2): own frame
     ~nogo_in (geometry_msgs/PolygonStamped): no-go polygons of the navigation layer for the planner, own frame
                                              (points' z is the polygon's number, as the planner reads it)
     ~waypoint_in (geometry_msgs/PointStamped): the planner's waypoint, shared frame
Out  ~odometry, ~scan, ~terrain, ~terrain_ext, ~nogo: the same in the shared frame (~nogo: x, y only)
     ~viewpoint_boundary (geometry_msgs/PolygonStamped): the scene's keep-in polygon (shared frame), every 5 s.
                                              Not published in a scene without a fence: the planner then has no
                                              viewpoint boundary, as in upstream's own indoor and tunnel launch files
     ~waypoint (geometry_msgs/PointStamped): the waypoint in the own frame, labelled ~waypoint_frame
Parameters
  ~frame             frame name of the own frame
  ~waypoint_frame    frame name written on the waypoint (default map): the name the receiver of ~waypoint accepts.
                     The environment's frame relay takes "map" only, and gives the
                     waypoint the own frame's name; with any other name it drops every waypoint.
  ~sensor_above_origin, ~sensor_above_ground   m, see Height above
  ~fence_parameters  namespace of the scene_fence parameters (keep_in, spawn_x, spawn_y, spawn_yaw); '' or not given
                     = the scene has no fence, and the two below are read instead
  ~start_pose        "x,y,yaw" of this robot in the scene (m, rad): where the simulator spawns it
  ~places, ~scene    the extent of each scene's place in x and y, {scene: [x0, y0, x1, y1]} (m, the scene's frame;
                     config/places.yaml), and this run's scene
  ~start_ground      height of the ground under the robots' start points, {scene: {robot: [x, y, height]}} (m, the scene's
                     frame; config/places.yaml). A scene in it needs a line for this robot, for the place it starts at (to
                     0.1 m): the node stops the run otherwise. A scene not in it: level, 0. The height used is written to
                     ~ground_under_start
  ~planner           namespace of the planner's parameters; its cell grid (kGridWorldCenterX/Y, kGridWorldXNum/YNum,
                     viewpoint_manager/number_x x resolution_x / 5 per cell) must hold the whole polygon, or without a
                     fence the whole place: the node stops the run otherwise
  ~link, ~range_m, ~robot   relay: the range the planner was given (whole metres) must be the free-space range of the
                     link relay (its threshold, the RF sim's frequency and this robot's transmit power), and the relay
                     must cut by RSSI: the node stops the run otherwise. ideal: not checked
"""
import math
import sys

import numpy as np


def own_to_shared(x, y, spawn):
    """Arrays or numbers x, y of the own frame -> the shared frame. spawn = (x, y, yaw)."""
    c, s = math.cos(spawn[2]), math.sin(spawn[2])
    return c * x - s * y + spawn[0], s * x + c * y + spawn[1]


def shared_to_own(x, y, spawn):
    c, s = math.cos(spawn[2]), math.sin(spawn[2])
    dx, dy = x - spawn[0], y - spawn[1]
    return c * dx + s * dy, -s * dx + c * dy


def yaw_times(q, yaw):
    """Quaternion (x, y, z, w) of the own frame -> the shared frame (turned about z by yaw)."""
    hz, hw = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
    x, y, z, w = q
    return (hw * x - hz * y, hw * y + hz * x, hw * z + hz * w, hw * w - hz * z)


def cloud_xyz_offsets(fields):
    """Byte offsets of the float32 fields x, y and z of a PointCloud2, or None when it has no such fields."""
    at = {f.name: f for f in fields}
    if any(n not in at or at[n].datatype != 7 for n in 'xyz'):
        return None
    return at['x'].offset, at['y'].offset, at['z'].offset


def cloud_to_shared(data, point_step, offsets, spawn, big_endian=False, dz=0.0):
    """The bytes of a PointCloud2 with x, y moved to the shared frame and z raised by dz; every other byte as it was."""
    n = len(data) // point_step
    if n == 0:
        return bytes(data)
    points = np.frombuffer(bytes(data), dtype=np.uint8, count=n * point_step).reshape(n, point_step).copy()
    f4 = np.dtype('>f4' if big_endian else '<f4')
    x = points[:, offsets[0]:offsets[0] + 4].copy().view(f4)[:, 0].astype(np.float64)
    y = points[:, offsets[1]:offsets[1] + 4].copy().view(f4)[:, 0].astype(np.float64)
    sx, sy = own_to_shared(x, y, spawn)
    points[:, offsets[0]:offsets[0] + 4] = sx.astype(f4).reshape(n, 1).view(np.uint8)
    points[:, offsets[1]:offsets[1] + 4] = sy.astype(f4).reshape(n, 1).view(np.uint8)
    if dz:
        z = points[:, offsets[2]:offsets[2] + 4].copy().view(f4)[:, 0].astype(np.float64) + dz
        points[:, offsets[2]:offsets[2] + 4] = z.astype(f4).reshape(n, 1).view(np.uint8)
    return points.tobytes()


def free_space_range_m(frequency_hz, tx_power_dbm, threshold_dbm):
    """Distance at which the RF sim's distance-only RSSI falls to the threshold (the link relay's own formula)."""
    return 299792458.0 / (4.0 * math.pi * frequency_hz) * 10.0 ** ((tx_power_dbm - threshold_dbm) / 20.0)


def numbers(text, count):
    """'a,b,...' -> a tuple of count finite numbers; None when the text is anything else."""
    try:
        values = tuple(float(v) for v in str(text).split(','))
    except ValueError:
        return None
    return values if len(values) == count and all(math.isfinite(v) for v in values) else None


def ground_under_start(heights, scene, robot, spawn, reach=0.1):
    """Height of the ground under the robot's start point: 0.0 in a scene without heights, None when the scene has heights
    but none for this robot at this place (heights = {scene: {robot: [x, y, height]}})."""
    if scene not in (heights or {}):
        return 0.0
    line = numbers(','.join(str(v) for v in (heights[scene] or {}).get(robot, [])), 3)
    if line is None or math.hypot(line[0] - spawn[0], line[1] - spawn[1]) > reach:
        return None
    return line[2]


def grid_holds(keep_in, center, cells_xy, cell_m):
    """True when every corner of the polygon lies inside the cell grid (cells_xy = (rows, columns)), one cell from its
    edge at least."""
    for x, y in keep_in:
        if abs(x - center[0]) > cell_m * (cells_xy[0] / 2.0 - 1) or abs(y - center[1]) > cell_m * (cells_xy[1] / 2.0 - 1):
            return False
    return True


def main():
    import rospy
    from geometry_msgs.msg import Point32, PointStamped, PolygonStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2

    rospy.init_node('mtare_frame')
    frame = rospy.get_param('~frame')
    waypoint_frame = rospy.get_param('~waypoint_frame', 'map')
    source = rospy.get_param('~fence_parameters', '')
    planner = str(rospy.get_param('~planner')).rstrip('/')
    scene = str(rospy.get_param('~scene', ''))
    if source:
        # roslaunch sets every parameter before it starts a node: a scene_fence without them is not there
        if not rospy.has_param(source + '/spawn_yaw'):
            rospy.logfatal('mtare_frame: the run has a scene fence for this robot, but there is no scene_fence node with its polygon '
                           'and start pose under %s: stopped, not run without the border', rospy.resolve_name(source))
            sys.exit(1)
        spawn = tuple(float(rospy.get_param(source + '/' + k)) for k in ('spawn_x', 'spawn_y', 'spawn_yaw'))
        keep_in = [(float(p[0]), float(p[1])) for p in rospy.get_param(source + '/keep_in')]
        held, what = keep_in, 'the scene fence'
    else:
        place = rospy.get_param('~places', {}).get(scene)
        spawn, place = numbers(rospy.get_param('~start_pose', ''), 3), numbers(','.join(str(v) for v in place or []), 4)
        if spawn is None or place is None or place[0] >= place[2] or place[1] >= place[3]:
            rospy.logfatal('mtare_frame: without a scene fence this robot\'s start pose "x,y,yaw" and the extent of the '
                           'scene\'s place [x0, y0, x1, y1] are needed (start_pose "%s", scene "%s", its place %s)',
                           rospy.get_param('~start_pose', ''), scene, place)
            sys.exit(1)
        keep_in = []
        held, what = [(place[0], place[1]), (place[2], place[1]), (place[2], place[3]), (place[0], place[3])], 'the place'
    above_origin, above_ground = rospy.get_param('~sensor_above_origin', ''), rospy.get_param('~sensor_above_ground', '')
    if above_origin == '' or above_ground == '':
        rospy.logfatal('mtare_frame: no height of this robot\'s LiDAR above its model origin or above the ground is '
                       'given (sensor_above_origin "%s", sensor_above_ground "%s"): the team\'s shared frame needs both',
                       above_origin, above_ground)
        sys.exit(1)
    ground = ground_under_start(rospy.get_param('~start_ground', {}), scene, str(rospy.get_param('~robot')), spawn)
    if ground is None:
        rospy.logfatal('mtare_frame: the robots of the scene %s start on ground of different heights, and %s is not given for '
                       'this start point (x %.3f, y %.3f): add its ground to start_ground of config/places.yaml', scene,
                       rospy.get_param('~robot'), spawn[0], spawn[1])
        sys.exit(1)
    rospy.set_param('~ground_under_start', ground)
    dz = float(above_ground) - float(above_origin) + ground
    if source and rospy.get_param(source + '/keep_out', []):
        rospy.logfatal('mtare_frame: the scene fence has keep_out areas, which are not connected to M-TARE')
        sys.exit(1)
    center = (float(rospy.get_param(planner + '/kGridWorldCenterX')), float(rospy.get_param(planner + '/kGridWorldCenterY')))
    cells = (int(rospy.get_param(planner + '/kGridWorldXNum')), int(rospy.get_param(planner + '/kGridWorldYNum')))
    cell_m = int(rospy.get_param(planner + '/viewpoint_manager/number_x')) * float(
        rospy.get_param(planner + '/viewpoint_manager/resolution_x')) / 5.0
    if not grid_holds(held, center, cells, cell_m):
        rospy.logfatal('mtare_frame: the planner\'s cell grid (%d x %d cells of %.2f m about %.1f, %.1f) does not hold '
                       '%s: give another middle (SKID_BASELINE_TEAM_GRID_CENTER)', cells[0], cells[1], cell_m,
                       center[0], center[1], what)
        sys.exit(1)
    if rospy.get_param('~link') == 'relay':
        relay, rf = rospy.get_param('~relay', '/skid_link_relay'), rospy.get_param('~rf_config', '/sionna_observation')
        while not rospy.is_shutdown() and not (rospy.has_param(relay + '/link_mode') and rospy.has_param(rf + '/frequency_hz')):
            rospy.logwarn_throttle(10.0, 'mtare_frame: waiting for the parameters of %s and %s', relay, rf)
            rospy.sleep(0.2)
        if rospy.get_param(relay + '/link_mode') != 'rssi':
            rospy.logfatal('mtare_frame: SKID_BASELINE_TEAM_LINK=relay needs a link relay that cuts by RSSI '
                           '(SKID_RELAY_LINK_MODE=rssi); with every message delivered use SKID_BASELINE_TEAM_LINK=ideal')
            sys.exit(1)
        relay_range = free_space_range_m(float(rospy.get_param(rf + '/frequency_hz')),
                                         float(rospy.get_param(rf + '/radios/' + rospy.get_param('~robot') + '/tx_power_dbm')),
                                         float(rospy.get_param(relay + '/threshold_dbm', -70.0)))
        if int(relay_range) != int(rospy.get_param('~range_m')):
            rospy.logfatal('mtare_frame: the planner was given a range of %d m, the link relay\'s free-space range is '
                           '%.3f m: set SKID_BASELINE_TEAM_RANGE_M=%d', int(rospy.get_param('~range_m')), relay_range, int(relay_range))
            sys.exit(1)
        rospy.loginfo('mtare_frame: planner range %d m = the link relay\'s free-space range %.3f m in whole metres',
                      int(rospy.get_param('~range_m')), relay_range)
    rospy.loginfo('mtare_frame: own frame %s -> shared frame by spawn x %.3f y %.3f yaw %.4f, z + %.4f (LiDAR %.4f m above '
                  'the ground, %.4f m above the model origin; ground under the start point %.3f m); cell grid %d x %d of %.2f m '
                  'about %.1f, %.1f holds %s%s',
                  frame, spawn[0], spawn[1], spawn[2], dz, float(above_ground), float(above_origin), ground,
                  cells[0], cells[1], cell_m, center[0], center[1], what,
                  '' if keep_in else '; no scene fence: the planner gets no viewpoint boundary')

    odometry_pub = rospy.Publisher('~odometry', Odometry, queue_size=5)
    waypoint_pub = rospy.Publisher('~waypoint', PointStamped, queue_size=2)
    boundary_pub = rospy.Publisher('~viewpoint_boundary', PolygonStamped, queue_size=1, latch=True)

    def odometry(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        p.x, p.y = own_to_shared(p.x, p.y, spawn)
        p.z += dz
        q.x, q.y, q.z, q.w = yaw_times((q.x, q.y, q.z, q.w), spawn[2])
        odometry_pub.publish(msg)

    def cloud_relay(name):
        pub = rospy.Publisher('~' + name, PointCloud2, queue_size=2)

        def relay(msg):
            offsets = cloud_xyz_offsets(msg.fields)
            if offsets is None:
                rospy.logerr_throttle(10.0, 'mtare_frame: %s has no float32 x, y, z: not passed on', name)
                return
            msg.data = cloud_to_shared(msg.data, msg.point_step, offsets, spawn, msg.is_bigendian, dz)
            pub.publish(msg)
        return relay

    def waypoint(msg):
        msg.point.x, msg.point.y = shared_to_own(msg.point.x, msg.point.y, spawn)
        msg.point.z -= dz
        msg.header.frame_id = waypoint_frame
        waypoint_pub.publish(msg)

    rospy.Subscriber('~odometry_in', Odometry, odometry, queue_size=5)
    for name in ('scan', 'terrain', 'terrain_ext'):
        rospy.Subscriber('~' + name + '_in', PointCloud2, cloud_relay(name), queue_size=2, buff_size=1 << 26)
    nogo_pub = rospy.Publisher('~nogo', PolygonStamped, queue_size=1)

    def nogo(msg):
        for p in msg.polygon.points:   # z is the polygon's number: kept
            p.x, p.y = own_to_shared(p.x, p.y, spawn)
        nogo_pub.publish(msg)

    rospy.Subscriber('~nogo_in', PolygonStamped, nogo, queue_size=1)
    rospy.Subscriber('~waypoint_in', PointStamped, waypoint, queue_size=2)

    if not keep_in:
        rospy.spin()
        return
    rate = rospy.Rate(0.2)
    while not rospy.is_shutdown():
        msg = PolygonStamped()
        msg.header.frame_id, msg.header.stamp = frame, rospy.Time.now()
        msg.polygon.points = [Point32(x=x, y=y, z=0.0) for x, y in keep_in]
        boundary_pub.publish(msg)
        rate.sleep()


if __name__ == '__main__':
    main()
