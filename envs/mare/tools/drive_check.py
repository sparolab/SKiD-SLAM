"""Drive check for MARE: /cmd_vel 0.3 m/s for 20 s; prints the odometry displacement, sim/wall time and the lidar rate."""
import time, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from rclpy.qos import qos_profile_sensor_data
rclpy.init(); n=Node('drive_check'); st={'odom':None,'clock':None,'lid':0,'w':0,'h':0}
n.create_subscription(Odometry,'/odom',lambda m: st.__setitem__('odom',m.pose.pose.position),10)
n.create_subscription(Clock,'/clock',lambda m: st.__setitem__('clock',m.clock.sec+m.clock.nanosec*1e-9),10)
def lc(m): st['lid']+=1; st['w']=m.width; st['h']=m.height
n.create_subscription(PointCloud2,'/lidar/points',lc,qos_profile_sensor_data)
pub=n.create_publisher(Twist,'/cmd_vel',10)
def spin(sec, cmd=None):
    t=time.time()
    while time.time()-t<sec:
        if cmd is not None: pub.publish(cmd)
        rclpy.spin_once(n,timeout_sec=0.1)
spin(3); p0=st['odom']; c0=st['clock']; l0=st['lid']; w0=time.time()
tw=Twist(); tw.linear.x=0.3; spin(20,tw); spin(3,Twist())
p1=st['odom']; c1=st['clock']; dw=time.time()-w0
print(f"odom start ({p0.x:.2f},{p0.y:.2f},{p0.z:.2f}) end ({p1.x:.2f},{p1.y:.2f},{p1.z:.2f}) moved {((p1.x-p0.x)**2+(p1.y-p0.y)**2)**.5:.2f} m")
print(f"sim {c1-c0:.1f} s in wall {dw:.1f} s (RTF {(c1-c0)/dw:.2f}); lidar {st['lid']-l0} msgs -> {(st['lid']-l0)/(c1-c0):.2f} Hz sim; cloud {st['h']}x{st['w']}")
