#!/usr/bin/env python3
"""Simulation geofence: keeps one robot's exploration planner on the finite terrain model.

The scene file gives a convex keep-in polygon in the simulator's world frame. A robot plans in its own frame
(<robot>/map: origin and heading of its start), which the robot itself cannot place in the scene. The simulator
can: it spawned the robot. This node takes the spawn pose from its launch arguments (it reads no topic and no
TF), turns the polygon into the robot's frame and gives the planner the outside of the polygon as areas it must
not plan into (GBPlanner's own input for such areas, gbplanner/untraversable_polygon; the planner checks them
with PlanningParams/geofence_checking_enable).

It is simulator knowledge used as a boundary of the test area only. Nothing else subscribes to its output:
mapping, registration, fusion and task allocation never see the polygon or the spawn pose.

The planner keeps areas it must stay out of, each a convex polygon. The outside of a convex keep-in polygon is
covered by one rectangle per edge: the edge, lengthened by depth_m at both ends, and depth_m deep outward. In the
robot's frame the rectangles are turned by the start heading; they stay exact (no axis-aligned approximation).

A scene whose edge has dents gives, besides keep_in, a list keep_out of convex polygons that fill them.
"""
import math


def is_convex_ccw(polygon):
    """True when the polygon (list of (x, y)) is convex with counter-clockwise vertices and no repeated vertex."""
    n = len(polygon)
    if n < 3:
        return False
    for i in range(n):
        (ax, ay), (bx, by), (cx, cy) = polygon[i], polygon[(i + 1) % n], polygon[(i + 2) % n]
        if (bx - ax) * (cy - by) - (by - ay) * (cx - bx) <= 0.0:
            return False
    return True


def world_to_own(point, spawn):
    """World (x, y) -> the frame of a robot spawned at spawn = (x, y, yaw): origin at the spawn point, x axis along
    the spawn heading."""
    dx, dy = point[0] - spawn[0], point[1] - spawn[1]
    c, s = math.cos(spawn[2]), math.sin(spawn[2])
    return (c * dx + s * dy, -s * dx + c * dy)


def inside(polygon, point, tol=0.0):
    """True when point is inside the convex counter-clockwise polygon (tol > 0: at least tol inside every edge)."""
    n = len(polygon)
    for i in range(n):
        (ax, ay), (bx, by) = polygon[i], polygon[(i + 1) % n]
        length = math.hypot(bx - ax, by - ay)
        if ((bx - ax) * (point[1] - ay) - (by - ay) * (point[0] - ax)) / length < tol:
            return False
    return True


def outside_rectangles(polygon, depth_m):
    """The outside of a convex counter-clockwise polygon as one rectangle per edge (4 corners each). Each rectangle
    has the edge's line as its inner side, reaches depth_m beyond both ends of the edge and depth_m outward."""
    if not is_convex_ccw(polygon):
        raise ValueError('the keep-in polygon must be convex with counter-clockwise vertices')
    if depth_m <= 0.0:
        raise ValueError('depth_m must be positive')
    rects = []
    n = len(polygon)
    for i in range(n):
        (ax, ay), (bx, by) = polygon[i], polygon[(i + 1) % n]
        length = math.hypot(bx - ax, by - ay)
        ux, uy = (bx - ax) / length, (by - ay) / length     # along the edge
        ox, oy = uy, -ux                                    # outward (right of a counter-clockwise edge)
        a = (ax - depth_m * ux, ay - depth_m * uy)
        b = (bx + depth_m * ux, by + depth_m * uy)
        rects.append([a, b, (b[0] + depth_m * ox, b[1] + depth_m * oy), (a[0] + depth_m * ox, a[1] + depth_m * oy)])
    return rects


def fence_areas(keep_in, spawn, depth_m, keep_out=()):
    """The areas for one robot's planner: the outside rectangles of keep_in and the polygons of keep_out, in the
    robot's own frame."""
    if not inside(keep_in, (spawn[0], spawn[1])):
        raise ValueError('the spawn point (%.1f, %.1f) is outside the keep-in polygon' % (spawn[0], spawn[1]))
    for area in keep_out:
        if not is_convex_ccw(area):
            raise ValueError('every keep-out polygon must be convex with counter-clockwise vertices')
        if inside(area, (spawn[0], spawn[1])):
            raise ValueError('the spawn point (%.1f, %.1f) is inside a keep-out polygon' % (spawn[0], spawn[1]))
    return [[world_to_own(p, spawn) for p in area] for area in outside_rectangles(keep_in, depth_m) + list(keep_out)]


def main():
    import rospy
    from geometry_msgs.msg import Point32, PolygonStamped

    rospy.init_node('scene_fence')
    keep_in = [(float(x), float(y)) for x, y in rospy.get_param('~keep_in')]
    spawn = (float(rospy.get_param('~spawn_x')), float(rospy.get_param('~spawn_y')), float(rospy.get_param('~spawn_yaw')))
    frame = rospy.get_param('~frame')
    depth_m = float(rospy.get_param('~depth_m', 300.0))
    keep_out = [[(float(x), float(y)) for x, y in area] for area in rospy.get_param('~keep_out', [])]
    areas = fence_areas(keep_in, spawn, depth_m, keep_out)
    pub = rospy.Publisher('gbplanner/untraversable_polygon', PolygonStamped, queue_size=len(areas))
    # The planner keeps every area it receives, so each one is sent once, when the planner listens.
    rate = rospy.Rate(2.0)
    while not rospy.is_shutdown() and pub.get_num_connections() == 0:
        rate.sleep()
    rospy.sleep(1.0)
    for area in areas:
        msg = PolygonStamped()
        msg.header.frame_id = frame
        msg.header.stamp = rospy.Time.now()
        msg.polygon.points = [Point32(x=x, y=y, z=0.0) for x, y in area]
        pub.publish(msg)
        rospy.sleep(0.2)
    rospy.loginfo('scene_fence: %d areas outside the scene polygon given to the planner in %s', len(areas), frame)
    rospy.spin()


if __name__ == '__main__':
    main()
