#!/usr/bin/env python3
# odom_eval.py EST_TOPIC OUT.txt : compares an estimator's odometry with /gt_odom during bag replay.
# Estimator pose is expressed in its own start frame; it is mapped to world with the GT pose at the
# estimator's first message (T_world_est0 = T_gt(t0) * T_est(t0)^-1). Every 10 s: pos/yaw error, path, drift.
import rclpy, math, sys, numpy as np
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
def T(p):
    q = p.orientation; x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = [p.position.x, p.position.y, p.position.z]; return M
st = lambda m: m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
rclpy.init(); n = rclpy.create_node('odom_eval', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
gt = []; S = {'A': None, 'next': None, 'path': 0.0, 'last': None, 'errs': []}
out = open(sys.argv[2], 'w')
def g(m):
    gt.append((st(m), T(m.pose.pose)))
    if len(gt) > 4000: del gt[:1000]
    p = gt[-1][1][:3, 3]
    if S['last'] is not None: S['path'] += np.linalg.norm(p[:2] - S['last'][:2])
    S['last'] = p
def near(t):
    if not gt: return None
    i = min(range(len(gt)), key=lambda k: abs(gt[k][0] - t))
    return gt[i][1] if abs(gt[i][0] - t) < 0.05 else None
def e(m):
    t = st(m); G = near(t)
    if G is None: return
    E = T(m.pose.pose)
    if S['A'] is None: S['A'] = G @ np.linalg.inv(E); S['next'] = t; S['t0'] = t
    W = S['A'] @ E; dp = np.linalg.norm(W[:3, 3] - G[:3, 3])
    yw = lambda M: math.atan2(M[1, 0], M[0, 0]); dy = math.degrees(abs(math.remainder(yw(W) - yw(G), 2 * math.pi)))
    S['errs'].append(dp)
    if t >= S['next']:
        S['next'] = t + 10.0
        out.write(f"t {t - S['t0']:6.1f} pos_err {dp:6.2f} m yaw_err {dy:5.1f} deg z_err {W[2,3]-G[2,3]:6.2f} path {S['path']:6.1f} m drift {100 * dp / max(S['path'], 1e-6):6.1f}%\n"); out.flush()
n.create_subscription(Odometry, '/gt_odom', g, 100); n.create_subscription(Odometry, sys.argv[1], e, 100)
try: rclpy.spin(n)
except BaseException: pass
finally:
    if S['errs']: out.write(f"END rmse {math.sqrt(np.mean(np.square(S['errs']))):.2f} m max {max(S['errs']):.2f} m path {S['path']:.1f} m n {len(S['errs'])}\n")
    out.close()
