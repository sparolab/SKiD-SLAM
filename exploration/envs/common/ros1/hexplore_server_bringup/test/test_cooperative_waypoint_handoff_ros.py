#!/usr/bin/env python3
"""Exercise real waypoint mux and guard on an isolated ROS master; no robot."""
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time
import xmlrpc.client


def main():
    root = Path(__file__).resolve().parents[3]
    out = Path(tempfile.mkdtemp(prefix='hexplore_waypoint_handoff_'))
    with socket.socket() as probe:
        probe.bind(('127.0.0.1', 0))
        port = probe.getsockname()[1]
    os.environ.update(ROS_MASTER_URI='http://127.0.0.1:%d' % port,
                      ROS_HOSTNAME='127.0.0.1', ROS_LOG_DIR=str(out/'ros_logs'))
    os.environ.pop('ROS_IP', None)
    children, streams = [], []

    def spawn(cmd, name):
        stream = (out/(name+'.log')).open('w')
        streams.append(stream)
        proc = subprocess.Popen(cmd, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
        children.append(proc)
        return proc

    def wait_for(predicate, timeout=12):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            if predicate(): return
            time.sleep(.04)
        raise AssertionError('timed out; logs: '+str(out))

    try:
        spawn(['roscore', '-p', str(port)], 'master')
        rpc = xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
        def master_ready():
            try: return rpc.getPid('/handoff_test')[0] == 1
            except OSError: return False
        wait_for(master_ready)
        import rospy
        from geometry_msgs.msg import PointStamped
        from nav_msgs.msg import Odometry
        from std_msgs.msg import Bool, Header
        rospy.init_node('handoff_test', disable_signals=True)
        mux_params = dict(pose_reference_mode='local_origin', expected_navigation_frame='robot1/map',
            tare_waypoint_topic='/robot1/gradient_nominal_waypoint', output_waypoint_topic='/robot1/way_point_selected',
            energy_waypoint_topic='/robot1/energy_return_waypoint', energy_return_active_topic='/robot1/energy_return_active',
            tare_waypoint_hold_s=1.5, tare_waypoint_state_topic='/robot1/state_estimation',
            cooperative_waypoint_topic='/robot1/mtare/waypoint', cooperative_commit_topic='/fleet/mtare/commit',
            cooperative_ack_topic='/robot1/mtare/waypoint_mux_switched')
        guard_params = dict(input_topic='/robot1/way_point_selected', output_topic='/robot1/way_point',
            state_topic='/robot1/state_estimation', fallback_frame='robot1/map',
            cooperative_commit_topic='/fleet/mtare/commit', cooperative_ack_topic='/robot1/mtare/waypoint_guard_switched')
        for node, params in (('energy_waypoint_mux', mux_params), ('finite_waypoint_guard', guard_params)):
            for key, value in params.items(): rospy.set_param('/robot1/'+node+'/'+key, value)
        waypoints, mux_ack, guard_ack = [], [], []
        subs = [rospy.Subscriber('/robot1/way_point', PointStamped, waypoints.append, queue_size=100),
                rospy.Subscriber('/robot1/mtare/waypoint_mux_switched', Bool,
                                 lambda m: mux_ack.append(m.data), queue_size=10),
                rospy.Subscriber('/robot1/mtare/waypoint_guard_switched', Bool,
                                 lambda m: guard_ack.append(m.data), queue_size=10)]
        old = rospy.Publisher('/robot1/gradient_nominal_waypoint', PointStamped, queue_size=10)
        cooperative = rospy.Publisher('/robot1/mtare/waypoint', PointStamped, queue_size=10)
        selected = rospy.Publisher('/robot1/way_point_selected', PointStamped, queue_size=10)
        state = rospy.Publisher('/robot1/state_estimation', Odometry, queue_size=10)
        commit = rospy.Publisher('/fleet/mtare/commit', Header, queue_size=1, latch=True)
        active = rospy.Publisher('/robot1/energy_return_active', Bool, queue_size=10)
        energy = rospy.Publisher('/robot1/energy_return_waypoint', PointStamped, queue_size=10)

        def start_nodes(suffix):
            mux = spawn([str(root/'devel/lib/hexplore_energy/energy_waypoint_mux'),
                         '__ns:=/robot1', '__name:=energy_waypoint_mux'], 'mux'+suffix)
            guard = spawn([str(root/'devel/lib/hexplore_server_bringup/finite_waypoint_guard'),
                           '__ns:=/robot1', '__name:=finite_waypoint_guard'], 'guard'+suffix)
            wait_for(lambda: (old.get_num_connections() and cooperative.get_num_connections() and
                     selected.get_num_connections() and state.get_num_connections() >= 2) or
                     mux.poll() is not None or guard.poll() is not None)
            assert mux.poll() is None and guard.poll() is None, 'node exited; logs: '+str(out)
            return mux, guard

        def point(x, stamp=None):
            msg = PointStamped(header=Header(stamp=stamp or rospy.Time.now(), frame_id='robot1/map'))
            msg.point.x = x
            return msg

        mux, guard = start_nodes('')
        odom = Odometry(header=Header(stamp=rospy.Time.now(), frame_id='robot1/map'))
        odom.pose.pose.orientation.w = 1
        state.publish(odom)
        time.sleep(.1)
        old.publish(point(5))
        wait_for(lambda: waypoints and waypoints[-1].point.x == 5)
        old.publish(point(-5))
        time.sleep(.2)
        assert waypoints[-1].point.x == 5, 'rapid independent waypoint change was not held'
        deadline = time.monotonic()+1.6
        while time.monotonic() < deadline:
            odom.header.stamp = rospy.Time.now()
            state.publish(odom)
            time.sleep(.2)
        old.publish(point(-5))
        wait_for(lambda: waypoints[-1].point.x == -5)
        old.publish(point(5))
        time.sleep(.2)
        assert waypoints[-1].point.x == -5, 'replacement target was not retained'
        old.publish(point(0))
        wait_for(lambda: waypoints[-1].point.x == 0)
        old.publish(point(5))
        wait_for(lambda: waypoints[-1].point.x == 5)
        # Energy return still takes priority over a retained exploration goal.
        active.publish(Bool(True))
        energy.publish(point(9))
        wait_for(lambda: waypoints[-1].point.x == 9)
        active.publish(Bool(False))
        time.sleep(.1)
        state.publish(odom)
        old.publish(point(5))
        wait_for(lambda: waypoints[-1].point.x == 5)
        odom.header.stamp = rospy.Time.now()
        odom.pose.pose.position.x = 1.6
        state.publish(odom)
        time.sleep(.1)
        old.publish(point(6))
        wait_for(lambda: waypoints[-1].point.x == 6)
        stamp = rospy.Time.now()
        commit.publish(Header(stamp=stamp, frame_id='fleet/map'))
        wait_for(lambda: mux_ack and mux_ack[-1] and guard_ack and guard_ack[-1])
        count = len(waypoints)
        old.publish(point(6))  # A delayed old planner message cannot regain ownership.
        selected.publish(point(7, stamp=stamp-rospy.Duration(.01)))
        time.sleep(.4)
        assert len(waypoints) == count, 'pre-commit waypoint crossed the new owner boundary'
        cooperative.publish(point(8))
        wait_for(lambda: len(waypoints) > count and waypoints[-1].point.x == 8)
        odom = Odometry(header=Header(stamp=rospy.Time.now(), frame_id='robot1/map'))
        odom.pose.pose.position.x = 1
        odom.pose.pose.orientation.w = 1
        state.publish(odom)
        time.sleep(.1)
        selected.publish(point(float('nan')))
        wait_for(lambda: waypoints[-1].point.x == 1)
        active.publish(Bool(True))
        energy.publish(point(9))
        wait_for(lambda: waypoints[-1].point.x == 9)
        active.publish(Bool(False))
        wait_for(lambda: waypoints[-1].point.x == 8)
        for node in ('energy_waypoint_mux', 'finite_waypoint_guard'):
            prefix = '/robot1/'+node+'/'
            rospy.set_param(prefix+'hexplore_cooperative_committed', True)
            rospy.set_param(prefix+'hexplore_cooperative_commit_sec', stamp.secs)
            rospy.set_param(prefix+'hexplore_cooperative_commit_nsec', stamp.nsecs)
        for proc in (mux, guard): os.killpg(proc.pid, signal.SIGINT)
        for proc in (mux, guard): proc.wait(timeout=8)
        mux, guard = start_nodes('_restart')
        time.sleep(.3)
        count = len(waypoints)
        old.publish(point(10))
        time.sleep(.3)
        assert len(waypoints) == count, 'restart restored independent waypoint ownership'
        deadline = time.monotonic()+12
        while time.monotonic() < deadline and not (len(waypoints) > count and waypoints[-1].point.x == 11):
            cooperative.publish(point(11))
            time.sleep(.1)
        assert len(waypoints) > count and waypoints[-1].point.x == 11, 'restarted handoff did not accept fresh cooperative goals'
        assert mux_ack[-1] and guard_ack[-1]
        print('PASS: one-way waypoint ownership, cache clearing, energy priority and restart')
    finally:
        for child in reversed(children):
            if child.poll() is None: os.killpg(child.pid, signal.SIGINT)
        for child in reversed(children):
            try: child.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait(timeout=5)
        for stream in streams: stream.close()


if __name__ == '__main__':
    main()
