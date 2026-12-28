#!/usr/bin/env python3
"""Goal test of one robot: ten goals one after the other through the robot's whole way from waypoint to wheels, legs or rotors, with the
exploration planner silent (launch argument goal_test). A goal counts as reached when the robot's own pose is within ~reach_m of it
(drone: also in height) before the time is up; then, or after the time, the next one is sent. Goals are given in map coordinates and
turned into the robot's frame with its start pose from the map file. Writes <log_dir>/goals_<robot>.json; checks compare it with ground
truth afterwards, this node does not read it."""
import json
import math


def to_robot(goal, start, z0=0.0):
    """map coordinates -> the robot's frame (origin and heading of the start); start = x y yaw_deg"""
    a, dx, dy = math.radians(start[2]), goal[0] - start[0], goal[1] - start[1]
    return math.cos(a) * dx + math.sin(a) * dy, -math.sin(a) * dx + math.cos(a) * dy, (goal[2] - z0) if len(goal) > 2 else 0.0


def main():
    import rospy
    import yaml
    from geometry_msgs.msg import PointStamped
    from nav_msgs.msg import Odometry
    rospy.init_node('goal_test')
    gp = rospy.get_param
    robot, reach, speed = gp('~robot'), float(gp('~reach_m', 0.5)), float(gp('~slow_mps', 0.15))
    start = next(v for k, v in json.load(open(gp('~map')))['starts'].items() if k.startswith(robot))
    world = yaml.safe_load(open(gp('~goals')))[robot]
    air = robot == 'robot3'
    goals = [to_robot(g, start, float(gp('~body_height_m', 0.193))) for g in world]
    pose, rows = [None], []
    pub = rospy.Publisher('/%s/way_point_raw' % robot, PointStamped, queue_size=1)

    def on(m):   # LiDAR pose -> height of the body
        p = m.pose.pose.position
        pose[0] = (p.x, p.y, p.z - float(gp('~lidar_z', 0.15)))
    rospy.Subscriber('/%s/state_estimation' % robot, Odometry, on, queue_size=1)
    rate = rospy.Rate(5)
    while not rospy.is_shutdown() and (pose[0] is None or not gp('/skid_exploration/spawn_ready', False)):
        rate.sleep()
    rospy.sleep(float(gp('~wait_s', 20.0)))                       # start hold, first maps, the drone's climb
    distance = lambda g: math.dist(pose[0][:3 if air else 2], g[:3 if air else 2])
    for i, g in enumerate(goals):
        t0, d0 = rospy.get_time(), distance(g)
        limit, best = 20.0 + d0 / speed, d0
        while not rospy.is_shutdown() and rospy.get_time() - t0 < limit and best > reach:
            m = PointStamped()
            m.header.stamp, m.header.frame_id = rospy.Time.now(), robot + '/map'
            m.point.x, m.point.y, m.point.z = g
            pub.publish(m)
            best = min(best, distance(g))
            rate.sleep()
        rows.append(dict(goal=i + 1, map_xy=world[i], start_distance_m=round(d0, 2), nearest_m=round(best, 2), reached=best <= reach, seconds=round(rospy.get_time() - t0, 1),
                         limit_s=round(limit, 1), t_end=round(rospy.get_time(), 2)))
        rospy.loginfo('%s goal %d: %s, nearest %.2f m, %.0f s', robot, i + 1, 'reached' if best <= reach else 'NOT reached', best, rows[-1]['seconds'])
        json.dump(dict(robot=robot, reached=sum(r['reached'] for r in rows), of=len(goals), done=i + 1 == len(goals), goals=rows), open('%s/goals_%s.json' % (gp('~log_dir'), robot), 'w'), indent=1)
    rospy.loginfo('%s GOAL TEST DONE: %d of %d', robot, sum(r['reached'] for r in rows), len(goals))
    rospy.spin()


if __name__ == '__main__':
    main()
