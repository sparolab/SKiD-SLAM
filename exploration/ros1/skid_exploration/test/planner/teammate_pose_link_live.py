#!/usr/bin/env python3
"""Live check of scripts/planner/teammate_pose_link.py without a simulator: its own roscore (port 11977), the node as robot1 and
made-up messages. By hand, with the workspace sourced: python3 teammate_pose_link_live.py ../../scripts/planner/teammate_pose_link.py"""
import math, subprocess, sys, time, os, signal
import rospy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Transform
from skid_msgs.msg import CommergeMapMergeState
node = sys.argv[1]
core = subprocess.Popen(['roscore', '-p', '11977'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:11977'
time.sleep(3)
subprocess.check_call(['rosparam', 'set', '/use_sim_time', 'false'])
n = subprocess.Popen(['python3', node, '__name:=teammate_pose_link', '__ns:=robot1', '_mates:=robot2,robot3', '_configured_speed:=0.5',
                      '_body_behind_m:=0.25', '_log_dir:=/tmp/pl_log', '~pose:=/robot1/state_estimation'])
rospy.init_node('checker')
got = {'self': [], 'mate': []}
rospy.Subscriber('/robot1/skid/out/coop_self', Odometry, lambda m: got['self'].append(m))
rospy.Subscriber('/robot1/gbplanner/coop/mate', Odometry, lambda m: got['mate'].append(m))
pose = rospy.Publisher('/robot1/state_estimation', Odometry, queue_size=5)
state = rospy.Publisher('/robot1/skid/map_merge/state', CommergeMapMergeState, queue_size=2)
m2 = rospy.Publisher('/robot1/skid/link/robot2/coop_self', Odometry, queue_size=5)
m3 = rospy.Publisher('/robot1/skid/link/robot3/coop_self', Odometry, queue_size=5)
time.sleep(3)
def od(x, y, z, yaw=0.0, frame='robot1/map', v=0.0):
    o = Odometry(); o.header.stamp = rospy.Time.now(); o.header.frame_id = frame
    o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = x, y, z
    o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2); o.twist.twist.linear.x = v; return o
ok = True
def check(name, cond, shown):
    global ok
    print(('ok   ' if cond else 'FAIL ') + name + ': ' + str(shown)); ok = ok and cond
# 1. own pose at 20 Hz for 9 s, driving +x at 0.4 m/s, yaw 90 deg: announcements every 2 s, body 0.25 m behind (-y)
t0 = time.time()
while time.time() - t0 < 9:
    pose.publish(od(0.4 * (time.time() - t0), 0.0, 1.0, math.pi / 2)); m2.publish(od(1.0, 2.0, 0.5, frame='robot2/map', v=0.3)) if int((time.time() - t0) * 20) % 20 == 0 else None
    time.sleep(0.05)
time.sleep(0.5)
s = got['self']
check('announcements in 9 s at a 2 s period', 4 <= len(s) <= 6, len(s))
gaps = [s[i + 1].header.stamp.to_sec() - s[i].header.stamp.to_sec() for i in range(len(s) - 1)]
check('period', all(1.95 <= g <= 2.15 for g in gaps), [round(g, 2) for g in gaps])
check('body centre 0.25 m behind the LiDAR along the heading', all(abs(m.pose.pose.position.y + 0.25) < 1e-6 for m in s), round(s[0].pose.pose.position.y, 3))
check('frame and speed before the horizon: configured', s[0].header.frame_id == 'robot1/map' and abs(s[1].twist.twist.linear.x - 0.5) < 1e-9, (s[0].header.frame_id, s[1].twist.twist.linear.x))
check('no teammate pose before this robot holds it', len(got['mate']) == 0, len(got['mate']))
# 2. keep driving until the path passes 6 m: the measured speed
while time.time() - t0 < 24:
    pose.publish(od(0.4 * (time.time() - t0), 0.0, 1.0, math.pi / 2)); time.sleep(0.05)
time.sleep(0.3)
check('measured speed once 6 m are covered', abs(got['self'][-1].twist.twist.linear.x - 0.4) < 0.03, round(got['self'][-1].twist.twist.linear.x, 3))
# 3. the merge holds robot2 (robot1/map <- robot2/map: +10 m in x, turned 90 deg), not robot3
st = CommergeMapMergeState(); st.aligned_robots = ['robot1', 'robot2']; st.local_map_frames = ['robot1/map', 'robot2/map']
a = Transform(); a.rotation.w = 1.0; b = Transform(); b.translation.x = 10.0; b.rotation.z, b.rotation.w = math.sin(math.pi / 4), math.cos(math.pi / 4)
st.transforms_common_from_local = [a, b]
for _ in range(3): state.publish(st); time.sleep(0.4)
time.sleep(1.0); got['mate'] = []
for _ in range(3):
    m2.publish(od(1.0, 2.0, 0.5, frame='robot2/map', v=0.3)); m3.publish(od(5.0, 5.0, 3.0, frame='robot3/map', v=0.6)); time.sleep(0.3)
time.sleep(0.5)
m = got['mate']
check('robot2 pose passed on after the merge, robot3 not', len(m) == 3 and all(x.child_frame_id == 'robot2/map' for x in m), [(x.child_frame_id) for x in m])
if m:
    p = m[0].pose.pose.position
    check('robot2 in the own frame: (1,2) turned 90 deg + 10 m = (8, 1, 0.5), speed 0.3', abs(p.x - 8) < 1e-6 and abs(p.y - 1) < 1e-6 and abs(p.z - 0.5) < 1e-6 and abs(m[0].twist.twist.linear.x - 0.3) < 1e-9 and m[0].header.frame_id == 'robot1/map', (round(p.x, 3), round(p.y, 3), round(p.z, 3), m[0].twist.twist.linear.x, m[0].header.frame_id))
topics = sorted(t for t, _ in rospy.get_published_topics() if 'robot1' in t and 'state_estimation' not in t and '/skid/link/' not in t and 'map_merge' not in t)
check('the node publishes these two topics only (no joined flag, no frame, no cells)', topics == ['/robot1/gbplanner/coop/mate', '/robot1/skid/out/coop_self'], topics)
print(open('/tmp/pl_log/teammate_pose_robot1.jsonl').read()[:700])
n.send_signal(signal.SIGINT); n.wait(); core.send_signal(signal.SIGINT); core.wait()
print('PASS' if ok else 'FAILED'); sys.exit(0 if ok else 1)
