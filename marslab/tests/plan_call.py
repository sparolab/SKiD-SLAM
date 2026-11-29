#!/usr/bin/env python3
"""Call /gbplanner_ros (PlannerSrv) N times and save the returned paths as JSON. Works on
ROS 1 (rospy) and ROS 2 (rclpy): python3 plan_call.py <ros1|ros2> <out.json> [N]"""
import json, sys
mode, out, N = sys.argv[1], sys.argv[2], int(sys.argv[3]) if len(sys.argv) > 3 else 3
res = []
if mode == 'ros1':
    import rospy
    from planner_msgs.srv import planner_srv, planner_srvRequest
    rospy.init_node('plan_call'); rospy.wait_for_service('/gbplanner_ros', 60)
    call = rospy.ServiceProxy('/gbplanner_ros', planner_srv)
    for _ in range(N):
        r = call(planner_srvRequest(bound_mode=0))
        res.append({'status': r.status, 'path': [[p.position.x, p.position.y, p.position.z] for p in r.path]})
else:
    import rclpy
    from planner_msgs.srv import PlannerSrv
    rclpy.init(); n = rclpy.create_node('plan_call'); c = n.create_client(PlannerSrv, '/gbplanner_ros')
    c.wait_for_service(timeout_sec=60)
    for _ in range(N):
        f = c.call_async(PlannerSrv.Request(bound_mode=0)); rclpy.spin_until_future_complete(n, f, timeout_sec=120)
        r = f.result(); res.append({'status': r.status, 'path': [[p.position.x, p.position.y, p.position.z] for p in r.path]})
json.dump(res, open(out, 'w'), indent=1); print([len(x['path']) for x in res])
