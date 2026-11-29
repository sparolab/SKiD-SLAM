#!/usr/bin/env python3
"""Top-down snapshot of GBPlanner on MarsLab: voxblox surface (by height), occupied
voxels near the rover's body height, planning graph, rover track and current path."""
import sys, numpy as np, rospy, sensor_msgs.point_cloud2 as pc2
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from visualization_msgs.msg import MarkerArray
from trajectory_msgs.msg import MultiDOFJointTrajectory
rospy.init_node('snap', anonymous=True)
out = sys.argv[1]; R = float(sys.argv[2]) if len(sys.argv) > 2 else 30
def get(t, ty, to=8):
    try: return rospy.wait_for_message(t, ty, to)
    except Exception: return None
o = get('/gt_odom', Odometry); x0, y0, z0 = o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z
fig, ax = plt.subplots(figsize=(8, 8), dpi=110)
s = get('/gbplanner_node/surface_pointcloud', PointCloud2, 15)
if s:
    a = np.array(list(pc2.read_points(s, ('x', 'y', 'z'))))
    if len(a): ax.scatter(a[:, 0], a[:, 1], c=a[:, 2] - z0, s=1, cmap='terrain', vmin=-2, vmax=2)
from nav_msgs.msg import Path
g = get('/vis/planning_global_graph', MarkerArray, 20); nv = 0
if g:
    for mk in g.markers:
        p = np.array([[q.x, q.y] for q in mk.points])
        if mk.ns == 'edges' and len(p) > 1:
            ax.plot(p[:len(p)//2*2, 0].reshape(-1, 2).T, p[:len(p)//2*2, 1].reshape(-1, 2).T, color='tab:blue', lw=0.5, alpha=0.7)
            nv = len(p) // 2
        elif mk.ns == 'frontier':
            if len(p): ax.scatter(p[:, 0], p[:, 1], s=14, c='magenta', marker='x', label='frontiers')
            elif mk.type in (1, 2, 3): ax.scatter([mk.pose.position.x], [mk.pose.position.y], s=14, c='magenta', marker='x')
pa = get('/gbplanner_path', Path, 3)
if pa and pa.poses:
    p = np.array([[q.pose.position.x, q.pose.position.y] for q in pa.poses])
    ax.plot(p[:, 0], p[:, 1], color='red', lw=2, label='latest GBPlanner path')
try:
    import json; h = np.array(json.load(open('/ws/marslab/runs/track.json')))
    ax.plot(h[:, 0], h[:, 1], color='k', lw=1.2, label='rover track')
except Exception: pass
ax.plot(x0, y0, 'o', color='orange', ms=10, label='rover')
ax.set_xlim(x0 - R, x0 + R); ax.set_ylim(y0 - R, y0 + R); ax.set_aspect('equal')
ax.set_title('GBPlanner on MarsLab (Jezero Plain) t=%.0f s  global graph edges %d' % (o.header.stamp.to_sec(), nv)); ax.legend(loc='upper right', fontsize=8)
fig.savefig(out, bbox_inches='tight'); print('saved', out)
