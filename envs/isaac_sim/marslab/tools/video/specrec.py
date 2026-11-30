# Save /<rover>/cameras/chase/image_raw as JPEG at HZ (sim time) into OUT/<rover>/<sim_ms>.jpg.
import os, sys, numpy as np, cv2, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
out, hz = sys.argv[1], float(sys.argv[2]); rovers = sys.argv[3:]
rclpy.init(); n = rclpy.create_node('chaserec'); last = {}
def cb(m, r):
    t = m.header.stamp.sec * 1000 + m.header.stamp.nanosec // 1000000
    if t - last.get(r, -10**9) < 1000 / hz: return
    last[r] = t; os.makedirs(f'{out}/{r}', exist_ok=True)
    a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, -1)[:, :, :3]
    if m.encoding.startswith('rgb'): a = a[:, :, ::-1]
    cv2.imwrite(f'{out}/{r}/{t:012d}.jpg', a, [cv2.IMWRITE_JPEG_QUALITY, 90])
for r in rovers:
    n.create_subscription(Image, f'/{r}/cameras/spectator/image_raw', lambda m, r=r: cb(m, r), qos_profile_sensor_data)
rclpy.spin(n)
