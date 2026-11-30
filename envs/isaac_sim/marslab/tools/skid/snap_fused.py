"""Snapshot of SKiD-SLAM's fused keyframe paths (run in the jazzy container): python3 snap_fused.py OUT.npz
For robot i (rover ns r): path (own odom frame) + odom->map from odometry_map and the matching solid/odometry."""
import sys, time, numpy as np, rclpy
from nav_msgs.msg import Odometry, Path
from rclpy.qos import QoSProfile
R = [('robot0', 'rover'), ('robot1', 'rover2'), ('robot2', 'rover3')]
rclpy.init(); n = rclpy.create_node('snap_fused')
path, mp, own = {}, {}, {}
def T(p):
    q = p.orientation; x, y, z, w = q.x, q.y, q.z, q.w
    M = np.eye(4)
    M[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    M[:3, 3] = [p.position.x, p.position.y, p.position.z]; return M
st = lambda h: h.stamp.sec + 1e-9 * h.stamp.nanosec
for rid, r in R:
    n.create_subscription(Path, f'/{rid}/skid_slam/mapping/path', lambda m, k=rid: path.__setitem__(k, np.array([[st(p.header)] + list(T(p.pose)[:3, 3]) for p in m.poses])), 1)
    n.create_subscription(Odometry, f'/{rid}/skid_slam/mapping/odometry_map', lambda m, k=rid: mp.setdefault(k, {}).__setitem__(round(st(m.header), 3), T(m.pose.pose)), 50)
    n.create_subscription(Odometry, f'/{r}_explore/solid/odometry', lambda m, k=rid: own.setdefault(k, {}).__setitem__(round(st(m.header), 3), T(m.pose.pose)), 50)
t0 = time.time()
while time.time() - t0 < 150 and (len(path) < 3 or any(not (set(mp.get(k, {})) & set(own.get(k, {}))) for k, _ in R[1:])):
    rclpy.spin_once(n, timeout_sec=0.5)
out = {}
for rid, _ in R:
    common = sorted(set(mp.get(rid, {})) & set(own.get(rid, {})))
    O2M = mp[rid][common[-1]] @ np.linalg.inv(own[rid][common[-1]]) if common else np.eye(4)
    p = path.get(rid, np.zeros((0, 4)))
    out[f'{rid}_own'] = p
    out[f'{rid}_fused'] = np.c_[p[:, 0], (np.c_[p[:, 1:4], np.ones(len(p))] @ O2M.T)[:, :3]] if len(p) else p
    out[f'{rid}_o2m'] = O2M
    print(rid, 'path', len(p), 'odom->map from', len(common), 'pairs', np.round(O2M[:2, 3], 2))
np.savez(sys.argv[1], **out)
