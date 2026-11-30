import rclpy, time, sys, numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
rclpy.init(); n = rclpy.create_node('grab3'); got = {}
for r in ['rover', 'rover2', 'rover3']:
    n.create_subscription(Image, f'/{r}/rgb/image_raw', lambda m, r=r: got.setdefault(r, m), qos_profile_sensor_data)
t0 = time.time()
while len(got) < 3 and time.time() - t0 < 90: rclpy.spin_once(n, timeout_sec=0.2)
for r, m in got.items():
    a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, -1)[:, :, :3]
    np.save(f'/ws/runs/trials/cam_{r}.npy', a); print(r, m.encoding, m.width, m.height)
