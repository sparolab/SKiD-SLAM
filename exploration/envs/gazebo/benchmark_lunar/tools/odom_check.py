#!/usr/bin/env python3
"""Drives a benchmark_lunar rover along a fixed cmd_vel plan and compares odometry estimates with ground truth.
  python3 odom_check.py ROVER [EST_TOPICS=fastlio/odometry,solid/odometry] [OUT_PREFIX] [PLAN=mixed|outback]
Ground truth is the rover's gt_odom (Gazebo p3d, base_link in the world). The estimates are imu_link poses; they are
moved to base_link (imu_link is 0.19 m ahead, 0.149 m above it) before the comparison.
mixed: straight, arcs, a turn in place (about 125 sim s); outback: out 40 s, turn around, back to the start (a loop
for SOLiD to close).
Ground truth is GNC's /odom (Unreal's physics pose of base_link). The estimate (base_link in its own start frame) is
placed in the GT frame with the GT pose at its first message. Commands are rate-limited (see ACC_V). Prints every 10 sim s and a summary; OUT.csv gets
t, gt xyz, est xyz, error."""
import math
import sys
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

ROVER = sys.argv[1] if len(sys.argv) > 1 else 'rover1'
ESTS = ['/%s/%s' % (ROVER, e) for e in (sys.argv[2] if len(sys.argv) > 2 else 'fastlio/odometry,solid/odometry').split(',')]
OUT = sys.argv[3] if len(sys.argv) > 3 else None
T_IMU_BASE = np.eye(4); T_IMU_BASE[:3, 3] = [-0.19, 0.0, -0.149]     # base_link in imu_link
# (sim seconds, v m/s, w rad/s)
PLANS = {
    'mixed': [(20, 0.3, 0.0), (15, 0.25, 0.15), (20, 0.3, 0.0), (15, 0.25, -0.15), (15, 0.3, 0.0), (12, 0.0, 0.35),
              (25, 0.3, 0.0)],
    'outback': [(40, 0.3, 0.0), (11.5, 0.0, 0.3), (2, 0.0, 0.0), (42, 0.3, 0.0)],   # ~180 deg incl. ramps
}
PLAN = PLANS[sys.argv[4] if len(sys.argv) > 4 else 'mixed']


def T(p):
    q = p.orientation
    x, y, z, w = q.x, q.y, q.z, q.w
    M = np.eye(4)
    M[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    M[:3, 3] = [p.position.x, p.position.y, p.position.z]
    return M


def yaw(M):
    return math.atan2(M[1, 0], M[0, 0])


st = lambda m: m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
rclpy.init()
n = rclpy.create_node('odom_check', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
gt, G_S = [], {'path': 0.0, 'last': None}
E = {e: {'A': None, 't0': None, 'next': 10.0, 'rows': []} for e in ESTS}


def on_gt(m):
    gt.append((st(m), T(m.pose.pose)))
    del gt[:-2000]
    p = gt[-1][1][:3, 3]
    if G_S['last'] is not None:
        G_S['path'] += float(np.linalg.norm(p - G_S['last']))
    G_S['last'] = p


def on_est(name, m):
    S = E[name]
    t = st(m)
    if not gt:
        return
    k = min(range(len(gt)), key=lambda i: abs(gt[i][0] - t))
    if abs(gt[k][0] - t) > 0.05:
        return
    G, Em = gt[k][1], T(m.pose.pose) @ T_IMU_BASE
    if S['A'] is None:
        S['A'], S['t0'] = G @ np.linalg.inv(Em), t
    W = S['A'] @ Em
    err = float(np.linalg.norm(W[:3, 3] - G[:3, 3]))
    dyaw = math.degrees((yaw(W) - yaw(G) + math.pi) % (2 * math.pi) - math.pi)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, G[2, 2]))))   # GT body z against world z
    S['rows'].append((t - S['t0'], *G[:3, 3], *W[:3, 3], err, dyaw, tilt))
    if name == ESTS[0] and t - S['t0'] >= S['next']:
        S['next'] += 10.0
        line = 't %5.1f s  path %6.2f m  tilt %5.1f deg' % (t - S['t0'], G_S['path'], tilt)
        for e in ESTS:
            if E[e]['rows']:
                line += '  | %s err %.3f m yaw %5.2f' % (e.split('/')[2], E[e]['rows'][-1][7], E[e]['rows'][-1][8])
        print(line, flush=True)


n.create_subscription(Odometry, '/%s/gt_odom' % ROVER, on_gt, 50)
for e in ESTS:
    n.create_subscription(Odometry, e, lambda m, e=e: on_est(e, m), qos_profile_sensor_data)
pub = n.create_publisher(Twist, '/%s/cmd_vel' % ROVER, 10)
clock = lambda: n.get_clock().now().nanoseconds * 1e-9

while rclpy.ok() and E[ESTS[0]]['A'] is None:      # wait for the first estimator
    rclpy.spin_once(n, timeout_sec=0.1)
# Stand still for 5 sim s first: FAST-LIO initializes gravity and the IMU biases from a static window, and driving off at
# its first pose put a 4.4 m offset into the estimate within the first 11 s on benchmark_lunar.
_t = clock()
while rclpy.ok() and clock() - _t < 5.0:
    pub.publish(Twist()); rclpy.spin_once(n, timeout_sec=0.05)
# Commands are rate-limited: in lunar gravity a step from 0.3 m/s to 0 (or a sudden steering change) tips the
# rover over (seen twice, at the end of the plan and at an arc-to-straight switch).
ACC_V, ACC_W = 0.1, 0.2          # m/s^2, rad/s^2
cur = {'v': 0.0, 'w': 0.0, 't': clock()}


def drive(v, w, dur):
    end = clock() + dur
    while rclpy.ok() and clock() < end:
        now = clock(); dt = max(0.0, now - cur['t']); cur['t'] = now
        for k, target, acc in (('v', v, ACC_V), ('w', w, ACC_W)):
            cur[k] += max(-acc * dt, min(acc * dt, target - cur[k]))
        cmd = Twist(); cmd.linear.x, cmd.angular.z = cur['v'], cur['w']
        pub.publish(cmd)
        rclpy.spin_once(n, timeout_sec=0.05)


for dur, v, w in PLAN:
    drive(v, w, dur)
drive(0.0, 0.0, 5)

for e in ESTS:
    R = np.array(E[e]['rows'])
    if not len(R):
        print('SUMMARY %s: no estimate matched ground truth' % e)
        continue
    print('SUMMARY %s: %.1f sim s, GT path %.2f m, %d poses, pos RMSE %.3f m (max %.3f), end err %.3f m (%.2f %% of '
          'path), end yaw err %.2f deg, max tilt %.1f deg' % (
              e, R[-1, 0], G_S['path'], len(R), math.sqrt(np.mean(R[:, 7] ** 2)), R[:, 7].max(), R[-1, 7],
              100 * R[-1, 7] / max(G_S['path'], 1e-6), R[-1, 8], R[:, 9].max()))
    if OUT:
        np.savetxt('%s_%s.csv' % (OUT, e.split('/')[2]), R, delimiter=',',
                   header='t,gt_x,gt_y,gt_z,est_x,est_y,est_z,err,yaw_err_deg,gt_tilt_deg', fmt='%.4f')
