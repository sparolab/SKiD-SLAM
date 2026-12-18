# Synthetic smoke-test bag for the lio_check tools: robot1 drives an arc in a walled box; consistent IMU and GT.
import sys, numpy as np, rosbag, rospy
sys.path.insert(0, sys.argv[2])
from cloud_io import make_cloud
from gazebo_msgs.msg import ModelStates
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Pose, Twist
out = sys.argv[1]; rng = np.random.default_rng(0)
def state(t):
    if t < 5: return np.array([0., 0, 0.3]), 0.0, np.zeros(3), 0.0, np.zeros(3)
    s = t - 5; w = 0.2; v = 1.0
    yaw = w * s; p = np.array([v / w * np.sin(yaw), v / w * (1 - np.cos(yaw)), 0.3])
    vel = np.array([v * np.cos(yaw), v * np.sin(yaw), 0]); acc = np.array([-v * w * np.sin(yaw), v * w * np.cos(yaw), 0])
    return p, yaw, vel, w, acc
# walls: random points on a 60 m box + ground
W = np.vstack([np.c_[rng.uniform(-30, 30, 4000), np.full(4000, s), rng.uniform(0, 5, 4000)] for s in (-25, 30)] +
              [np.c_[np.full(4000, s), rng.uniform(-25, 30, 4000), rng.uniform(0, 5, 4000)] for s in (-30, 30)] +
              [np.c_[rng.uniform(-30, 30, 8000), rng.uniform(-25, 30, 8000), np.zeros(8000)]] +
              [np.c_[rng.uniform(-30, 30, 300) , rng.uniform(-25, 30, 300), rng.uniform(0, 3, 300)]])
mount = np.array([0, 0, 0.4877])
with rosbag.Bag(out, "w") as b:
    for k in range(1, 40 * 1000):
        t = k / 1000.0; st = rospy.Time.from_sec(t)
        p, yaw, vel, w, acc = state(t)
        c, s_ = np.cos(yaw), np.sin(yaw); R = np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])
        if k % 5 == 0:
            m = ModelStates(); m.name = ["ground", "robot1"]
            ps = Pose(); ps.position.x, ps.position.y, ps.position.z = p; ps.orientation.z = np.sin(yaw / 2); ps.orientation.w = np.cos(yaw / 2)
            tw = Twist(); tw.linear.x, tw.linear.y, tw.linear.z = vel; tw.angular.z = w
            m.pose = [Pose(), ps]; m.twist = [Twist(), tw]; b.write("/gazebo/model_states", m, st)
            im = Imu(); im.header.stamp = st
            # IMU at mount: same rotation; centripetal at mount is zero (mount on z axis)
            f = R.T @ (acc + [0, 0, 9.8]) + rng.normal(0, 2e-4, 3)
            im.linear_acceleration.x, im.linear_acceleration.y, im.linear_acceleration.z = f
            im.angular_velocity.z = w + rng.normal(0, 2e-4)
            b.write("/robot1/imu/data", im, st)
        if k % 100 == 0:
            pl = p + R @ mount; loc = (W - pl) @ R
            loc = loc[np.linalg.norm(loc, axis=1) < 60]
            b.write("/robot1/velodyne_points", make_cloud(st, "robot1/velodyne", loc, np.ones(len(loc))), st)
