#!/usr/bin/env python3
"""Logs at 2 Hz, per robot, the simulator's ground-truth pose, the odometry pose and the velocity command, and with
SKID_MTARE_COOPERATIVE=true also the plans and observations of the cooperative planner. For diagnosis only: no node reads it."""
import json, math, os, sys, threading, rospy
import numpy as np
from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from tf.transformations import euler_from_quaternion as eul
from skid_msgs.msg import CooperativePlan, ExplorationInfo, RevisionedCloud
from sensor_msgs.msg import PointField

out = open(sys.argv[1], 'w')
gt, lio, commands = {}, {}, {}
plans, observations = {}, {}
# run_scene.sh exports the size of the fleet; robots 1-3 are always listed, also when fewer take part
ROBOTS = ['robot%d' % n for n in range(1, max(3, int(os.environ.get('SKID_ROBOT_COUNT', '3'))) + 1)]
observed = {r: set() for r in ROBOTS}
observation_revision, observation_stamp = {}, {}
cell_status, cell_revision, covered_changes = {}, None, []
lock = threading.Lock()
def on_gt(m):
    for n, p in zip(m.name, m.pose):
        if n in observed:
            q = p.orientation
            gt[n] = [p.position.x, p.position.y, p.position.z] + [math.degrees(v) for v in eul([q.x, q.y, q.z, q.w])]
def mk(r):
    def cb(o):
        p, q = o.pose.pose.position, o.pose.pose.orientation
        lio[r] = [p.x, p.y, p.z] + [math.degrees(v) for v in eul([q.x, q.y, q.z, q.w])]
    return cb
def command_callback(r):
    def cb(m):
        commands[r] = dict(receipt_stamp_s=rospy.Time.now().to_sec(),
                           linear_xyz=[m.linear.x, m.linear.y, m.linear.z],
                           angular_xyz=[m.angular.x, m.angular.y, m.angular.z])
    return cb

def plan_callback(r):
    def cb(m):
        path = [(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in m.global_path.poses]
        local = [(p.pose.position.x, p.pose.position.y, p.pose.position.z) for p in m.local_path.poses]
        path_length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
        row = dict(stamp_s=m.header.stamp.to_sec(), reason=m.reason, actionable=m.actionable,
                   assignment_generation=m.assignment_generation, cells=list(m.ordered_cell_ids),
                   position=[m.self_position.x, m.self_position.y, m.self_position.z],
                   goal=list(path[-1]) if path else None, path_length_m=path_length if path else None,
                   global_path_xyz=path, local_path_xyz=local,
                   waypoint=[m.waypoint.x, m.waypoint.y, m.waypoint.z] if m.actionable else None)
        with lock:
            plans[r] = row
    return cb

def scan_callback(r):
    def cb(m):
        stamp = m.header.stamp.to_sec()
        if not m.map_transform_revision or stamp <= observation_stamp.get(r, -1.) + 1.9:
            return
        cloud = m.cloud
        fields = {f.name: f for f in cloud.fields}
        if any(axis not in fields or fields[axis].datatype not in (PointField.FLOAT32, PointField.FLOAT64)
               for axis in ('x', 'y', 'z')) or not cloud.width or not cloud.height:
            return
        endian = '>' if cloud.is_bigendian else '<'
        try:
            xyz = []
            for axis in ('x', 'y', 'z'):
                f = fields[axis]
                dtype = np.dtype(endian + ('f4' if f.datatype == PointField.FLOAT32 else 'f8'))
                xyz.append(np.ndarray((cloud.height, cloud.width), dtype=dtype, buffer=cloud.data,
                                      offset=f.offset, strides=(cloud.row_step, cloud.point_step)).reshape(-1))
            points = np.column_stack(xyz)
            points = points[np.isfinite(points).all(axis=1)]
            # Count measured surface-hit voxels only. They are a repeatable
            # observation-growth indicator, not a free-volume/coverage claim.
            voxels = np.unique(np.floor(points / .5).astype(np.int64), axis=0)
        except (ValueError, TypeError, BufferError, OverflowError):
            return
        with lock:
            if observation_revision.get(r) != m.map_transform_revision:
                observed[r].clear()
                observation_revision[r] = m.map_transform_revision
            observed[r].update(map(tuple, voxels.tolist()))
            observation_stamp[r] = stamp
            observations[r] = dict(stamp_s=stamp, map_transform_revision=m.map_transform_revision,
                                   measured_hit_voxels_0_5m=len(observed[r]))
    return cb

def coordinator_callback(m):
    global cell_revision
    if not m.map_transform_revision or not m.planning_session:
        return
    with lock:
        if cell_revision != m.map_transform_revision:
            cell_status.clear()
            cell_revision = m.map_transform_revision
        for cell in m.cells:
            previous = cell_status.get(cell.id)
            if previous == 1 and cell.status == 2:
                owners = [r for r, p in plans.items() if p['actionable'] and
                          p['reason'] != 'local_graph_recovery' and len(p['cells']) > 2 and
                          cell.id == p['cells'][1] and 0 <= m.header.stamp.to_sec()-p['stamp_s'] <= 3.]
                covered_changes.append(dict(stamp_s=m.header.stamp.to_sec(), cell=cell.id,
                                            assigned_robots=owners, map_transform_revision=cell_revision))
            cell_status[cell.id] = cell.status

rospy.init_node('gt_diag_logger', anonymous=True)
rospy.Subscriber('/gazebo/model_states', ModelStates, on_gt, queue_size=1)
if os.environ.get('SKID_MTARE_COOPERATIVE') == 'true':
    rospy.Subscriber('/robot1/exploration_info', ExplorationInfo, coordinator_callback, queue_size=1)
for r in ROBOTS:
    rospy.Subscriber('/%s/state_estimation' % r, Odometry, mk(r), queue_size=1)
    rospy.Subscriber('/%s/cmd_vel' % r, Twist, command_callback(r), queue_size=1)
    if os.environ.get('SKID_MTARE_COOPERATIVE') == 'true':
        rospy.Subscriber('/%s/mtare/planner/cooperative_plan' % r, CooperativePlan,
                         plan_callback(r), queue_size=1)
        rospy.Subscriber('/cooperative_observation_recorder/robots/%s/revisioned_scan' % r,
                         RevisionedCloud, scan_callback(r), queue_size=1, buff_size=2**24)
rate = rospy.Rate(2)
while not rospy.is_shutdown():
    if gt:
        with lock:
            row = dict(t=rospy.Time.now().to_sec(), gt=gt.copy(), lio=lio.copy(), cmd_vel=commands.copy(),
                       cooperative_plans=plans.copy(), measured_observations=observations.copy(),
                       covered_cell_transitions=covered_changes[:])
            covered_changes.clear()
        out.write(json.dumps(row) + '\n'); out.flush()
    try:
        rate.sleep()
    except rospy.ROSInterruptException:
        break
