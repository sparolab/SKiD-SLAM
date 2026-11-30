# Record the rovers' onboard RGB at 1 Hz sim time into OUT/<rover>/<sim_ms>.npy (for videos after the run).
import os, sys, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
out = sys.argv[1]; rovers = sys.argv[2:]
rclpy.init(); n = rclpy.create_node('camrec'); last = {}
def cb(m, r):
    t = m.header.stamp.sec * 1000 + m.header.stamp.nanosec // 1000000
    if t - last.get(r, -10**9) < 1000: return
    last[r] = t; os.makedirs(f'{out}/{r}', exist_ok=True)
    np.save(f'{out}/{r}/{t:012d}.npy', np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, -1)[:, :, :3])
for r in rovers:
    n.create_subscription(Image, f'/{r}/rgb/image_raw', lambda m, r=r: cb(m, r), qos_profile_sensor_data)
rclpy.spin(n)
