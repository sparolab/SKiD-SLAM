# Overlay-video bag -> npz for single_video.py:  bag2npz.py BAG OUT.npz cute|gbp
#   cute: /travel_map (CUTE's continuous traversability cost 0..1 + elevation), as recorded.
#   gbp : /elevation_map (0.5 m, GBPlanner's ground map) -> GBPlanner's own geometric rule, drawn as cost:
#         cells whose local slope exceeds max_inclination (30 deg) = 1 (red), else 0 (green). Resampled to 0.2 m.
# Keys: gt (t,x,y,z,qx,qy,qz,qw), maps, elev, info (t,res,cx,cy,Lx,Ly), path_t, path_<i>.
import sys, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry, Path
from rosgraph_msgs.msg import Clock

bag, out_npz, mode = sys.argv[1], sys.argv[2], sys.argv[3]
MAX_INCL = np.radians(30.0)   # gbplanner_config.yaml max_inclination 0.5236
topic = "/travel_map" if mode == "cute" else "/elevation_map"
rd = rosbag2_py.SequentialReader()
rd.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
rd.set_filter(rosbag2_py.StorageFilter(topics=[topic, "/gbplanner_path", "/rover/GT_Trajectory", "/clock"]))
gt, maps, elev, info, paths, pt = [], [], [], [], [], []
simnow, last_map = 0.0, -1e9
st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9


def layer(m, name):
    rows, cols = m.data[0].layout.dim[1].size, m.data[0].layout.dim[0].size
    a = np.array(m.data[m.layers.index(name)].data, np.float32).reshape(cols, rows).T
    a = np.roll(np.roll(a, -m.outer_start_index, 0), -m.inner_start_index, 1)
    return a[::-1, ::-1].T


while rd.has_next():
    t, d, _ = rd.read_next()
    if t == "/clock":
        c = deserialize_message(d, Clock).clock; simnow = c.sec + c.nanosec * 1e-9
    elif t == "/rover/GT_Trajectory":
        m = deserialize_message(d, Odometry); p, q = m.pose.pose.position, m.pose.pose.orientation
        gt.append((st(m.header), p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    elif t == topic:
        m = deserialize_message(d, GridMap); tm = st(m.header) or simnow
        if tm - last_map < 1.0:   # ~1 Hz is enough for the video
            continue
        last_map = tm
        res, Lx, Ly = m.info.resolution, m.info.length_x, m.info.length_y
        cx, cy = m.info.pose.position.x, m.info.pose.position.y
        e = layer(m, "elevation")
        if mode == "cute":
            a = layer(m, "traversability")
        else:
            gy, gx = np.gradient(e, res)   # rows = y, cols = x (same layout as the CUTE maps above)
            slope = np.arctan(np.hypot(gx, gy))
            a = np.where(np.isfinite(slope), (slope > MAX_INCL).astype(np.float32), np.nan)
            k = int(round(res / 0.2))   # 0.5 m -> 0.2 m cells (nearest), so the 0.2 m world grid has no holes
            if k > 1:
                a = np.kron(a, np.ones((k, k), np.float32)); e = np.kron(e, np.ones((k, k), np.float32)); res = res / k
        maps.append(a); elev.append(e); info.append((tm, res, cx, cy, Lx, Ly))
    else:
        m = deserialize_message(d, Path)
        xy = np.array([(q.pose.position.x, q.pose.position.y) for q in m.poses]) if m.poses else np.zeros((0, 2))
        paths.append(xy); pt.append(st(m.header) if m.header.stamp.sec else simnow)

out = {"gt": np.array(gt), "maps": np.array(maps, np.float16), "elev": np.array(elev, np.float32),
       "info": np.array(info), "path_t": np.array(pt)}
for i, p in enumerate(paths):
    out[f"path_{i}"] = p
np.savez_compressed(out_npz, **out)
print({k: v.shape for k, v in out.items() if not k.startswith("path_")}, len(paths), "paths")
