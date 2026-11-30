#!/usr/bin/env python3
"""Save one /rover/rgb/image_raw frame (ROS 2, Isaac Sim Python) to the path in argv[1]."""
import rclpy, time, sys, numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from PIL import Image as PI
rclpy.init(); n=Node('grab'); got=[]
n.create_subscription(Image,'/rover/rgb/image_raw',lambda m: got.append(m),qos_profile_sensor_data)
t0=time.time()
while not got and time.time()-t0<60: rclpy.spin_once(n,timeout_sec=0.2)
m=got[0]; print(m.encoding,m.width,m.height)
a=np.frombuffer(bytes(m.data),np.uint8).reshape(m.height,m.width,-1)[:,:,:3]
PI.fromarray(a).save(sys.argv[1]); print('saved')
