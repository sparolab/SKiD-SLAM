#!/usr/bin/env python3
"""set_sim_rtf.py FACTOR [HOLD_S]: cap the running simulation at FACTOR x real time (SKID_SIM_RTF_MAX of run_scene.sh)
and keep the cap in force.   set_sim_rtf.py --read: print the cap in force now (one line; exit 1 if no answer).

Gazebo's max_update_rate is set to FACTOR / time step through /gazebo/set_physics_properties; every other physics
property is written back as read. One write is not enough: a write made while the simulator is still starting can
be undone (seen in two runs: 200 Hz written, accepted, and 1000 Hz again a minute later, the run at twice the
cap). So the value is read back and written again whenever it is not the cap:
  start   every 0.5 s of wall time, from the first answer of the simulator until the cap has stayed in force for
          HOLD_S seconds of wall time without a write (default 120). Only time in which Gazebo's physics
          reconfigure server is up (/gazebo/set_parameters) and simulated time advances counts: while the
          simulator loads its world and models, simulated time stands still for minutes;
  after   every 10 s of wall time until the simulator is gone or this process is stopped (run_scene.sh stops it
          with the run).
Every write and every loss is one line on stdout (run_scene.sh: <run folder>/sim_rtf.log): wall clock, simulated
time, what was read, what was written. The line "in force ..." is the record that the cap held.
The simulation can still run slower than the cap, never faster. FACTOR 0: nothing is done (no cap).
Uses ROS_MASTER_URI of the run; waits for the simulator's services (it may still be starting)."""
import sys
import time

import rosgraph
import rospy
from gazebo_msgs.srv import GetPhysicsProperties, GetWorldProperties, SetPhysicsProperties

FAST_S, SLOW_S = 0.5, 10.0


def say(sim, text):
    print('%s sim %s %s' % (time.strftime('%H:%M:%S'), 'unknown' if sim is None else '%.1f s' % sim, text), flush=True)


class Cap:
    def __init__(self):
        self.get = rospy.ServiceProxy('/gazebo/get_physics_properties', GetPhysicsProperties)
        self.set = rospy.ServiceProxy('/gazebo/set_physics_properties', SetPhysicsProperties)
        self.world = rospy.ServiceProxy('/gazebo/get_world_properties', GetWorldProperties)

    def sim_time(self):
        try:
            return self.world().sim_time
        except (rospy.ServiceException, rospy.ROSException):
            return None

    def reconfigure_up(self):
        try:
            return rosgraph.Master('/set_sim_rtf').lookupService('/gazebo/set_parameters') is not None
        except (rosgraph.MasterException, OSError):
            return False


def describe(p):
    rate, step = p.max_update_rate, p.time_step
    return 'max_update_rate %.0f Hz, time step %.4f s: %s' % (
        rate, step, 'no cap' if rate <= 0 else '%.2f x real time' % (rate * step))


def read_once(timeout_s=5.0):
    rospy.init_node('read_sim_rtf', anonymous=True, disable_signals=True)
    try:
        rospy.wait_for_service('/gazebo/get_physics_properties', timeout_s)
        print(describe(Cap().get()), flush=True)
        return 0
    except (rospy.ServiceException, rospy.ROSException) as e:
        print('no answer from the simulator (%s)' % e, flush=True)
        return 1


def main():
    if len(sys.argv) > 1 and sys.argv[1] == '--read':
        return read_once()
    factor = float(sys.argv[1])
    hold = float(sys.argv[2]) if len(sys.argv) > 2 else 120.0
    if not factor > 0:
        print('no cap')
        return 0
    rospy.init_node('set_sim_rtf', anonymous=True, disable_signals=True)
    rospy.wait_for_service('/gazebo/get_physics_properties', 300)
    rospy.wait_for_service('/gazebo/set_physics_properties', 60)
    cap = Cap()
    writes = losses = 0
    since = None            # wall time since which the cap has been read back without a write, simulation running
    held = up = False
    last_sim = None
    silent = None           # wall time since which the simulator has not answered
    say(cap.sim_time(), 'cap %.2f x real time asked; read back every %.1f s until it has held %.0f s' % (factor, FAST_S, hold))
    while True:
        try:
            p = cap.get()
            sim = cap.sim_time()
            running = sim is not None and last_sim is not None and sim > last_sim
            last_sim = sim
            rate = factor / p.time_step
            if abs(p.max_update_rate - rate) > 1e-6 * rate:
                if writes:
                    losses += 1
                r = cap.set(p.time_step, rate, p.gravity, p.ode_config)
                writes += 1
                say(sim, '%s max_update_rate %.0f -> %.0f Hz (%.2f x real time): %s %s' % (
                    'LOST, written again:' if writes > 1 else 'written:', p.max_update_rate, rate, factor,
                    r.success, r.status_message))
                since, held = None, False
            elif not held:
                if not up and cap.reconfigure_up():
                    up = True
                    say(sim, "Gazebo's physics reconfigure server is up; cap read back: %s" % describe(p))
                if not (up and running):
                    since = None
                elif since is None:
                    since = time.time()
                    say(sim, 'simulated time advances; cap read back: %s' % describe(p))
                if since is not None and time.time() - since >= hold:
                    held = True
                    say(sim, 'in force: %s, read back unchanged for %.0f s; writes %d, lost %d; now read back every %.0f s' % (
                        describe(p), hold, writes, losses, SLOW_S))
        except (rospy.ServiceException, rospy.ROSException) as e:
            # the simulator is gone (end of the run), or does not answer while it loads
            if held or rospy.is_shutdown():
                say(None, 'simulator gone (%s); writes %d, lost %d' % (str(e)[:60], writes, losses))
                return 0
            since = None
            silent = silent or time.time()
            if time.time() - silent > 300.0:
                say(None, 'no answer from the simulator for 300 s (%s); cap NOT confirmed; writes %d, lost %d' % (
                    str(e)[:60], writes, losses))
                return 1
        except KeyboardInterrupt:
            say(None, 'stopped; writes %d, lost %d, cap %s' % (writes, losses, 'in force' if held else 'NOT confirmed'))
            return 0
        else:
            silent = None
        try:
            time.sleep(SLOW_S if held else FAST_S)
        except KeyboardInterrupt:
            say(None, 'stopped; writes %d, lost %d, cap %s' % (writes, losses, 'in force' if held else 'NOT confirmed'))
            return 0


if __name__ == '__main__':
    sys.exit(main())
