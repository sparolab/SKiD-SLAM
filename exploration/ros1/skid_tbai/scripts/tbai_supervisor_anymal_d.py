#!/usr/bin/env python3
"""Supervisor of one simulated ANYmal D that walks with tbai_bob's learned blind policy (SKID_R<n>_ROBOT=anymal_d).

It is tbai_supervisor.py (start-up, command gate, fall rule, recovery, placing, logging) with four differences:
  node      one tbai node, tbai_ros_bob's simple_blind (50 Hz, no MPC node, no gait schedule), from ~env_d
            (SKID_ANYMAL_D_ENV: policy, model and node are not in this repository)
  standing  the policy steps on the spot at zero command and drifts downhill, while the odometry's start-up gate needs a
            still IMU. After a (re)start the robot stands in tbai's static pose (STAND). Where the ANYmal C changes its
            gait (the gate: first command that is not zero -> walking; idle_stance_s without one -> standing) the
            policy (BOB) and HOLD are selected: HOLD, added to the policy's node, keeps the joints where they are once
            all four feet are down. STAND would drag the feet to its wide pose; on 6 degrees the robot fell over it
  yaw       the yaw command goes to the policy x 1/8: tbai_bob passes on 2 x the command (BobController.cpp, fillCommand),
            while the policy reads yaw rates at 0.25 per rad/s (ANG_VEL_SCALE, as for its own yaw rate)
  start     ~spawn_pose "x y z roll pitch yaw" (m, rad; SKID_ANYMAL_D_SPAWN, computed from the ground at the start place): from its
            insertion on the robot is held there in the stand pose, its feet just above the ground, until its joint
            controller runs and STAND is reached; then it is let go, once. It must then stand: there is no second attempt
            and no pose reset, the run ends. Without ~spawn_pose, and after a fall, it is set upright as the ANYmal C is, once
            it lies still (this node is up while the robot still drops from its spawn height; tbai's MPC needs longer)
"""
import math
import os
import subprocess
import sys
import threading
import time

import rospy
import yaml
from controller_manager_msgs.srv import ListControllers
from gazebo_msgs.msg import ModelState
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import tbai_supervisor as base  # noqa: E402

base.TBAI_NAME = 'anymal_d'
base.STAND_HEIGHT = 0.68       # base above the ground when set down (feet 0.585 m below the base in the stand pose; C 0.62 for 0.54)
YAW_SCALE = 0.25 / 2.0
UPRIGHT = ('STAND', 'BOB', 'HOLD')     # the controllers that hold the robot up; SIT is tbai's fall-back


class ScaledYaw:
    """publisher of the command for the policy"""

    def __init__(self, publisher):
        self.publisher = publisher

    def publish(self, twist):
        twist.angular.z *= YAW_SCALE
        self.publisher.publish(twist)


class SupervisorD(base.Supervisor):
    # The base class asks for 'WBC' and takes any other controller for a fall-back. Here STAND and BOB hold the robot up.
    @property
    def ctl(self):
        return 'WBC' if self.active in UPRIGHT else self.active

    @ctl.setter
    def ctl(self, value):
        self.active = value

    holding = started = place_done = False      # the start at ~spawn_pose: held there; let go

    def write_config(self):
        self.env_d = rospy.get_param('~env_d', '/opt/anymal_d')
        source = os.path.join(self.env_d, 'config_anymal_d_blind.yaml')
        if not os.path.isfile(source):
            rospy.logfatal('tbai: no ANYmal D environment in %s (SKID_ANYMAL_D_ENV)', self.env_d)
            raise SystemExit(2)
        cfg = yaml.safe_load(open(source))
        cfg.update(robot_name=base.TBAI_NAME, joint_names=base.JOINTS, base_name='base', state_topic=self.ns + '/tbai/state',
                   command_topic=self.ns + '/tbai/command', change_controller_topic=self.ns + '/tbai/change_controller',
                   estimator_type='ground_truth')
        cfg['reference_generator']['type'] = 'twist'
        cfg['reference_generator']['twist']['topic'] = self.ns + '/tbai/cmd_vel'
        self.cfg_file = os.path.join(self.work, 'tbai.yaml')
        yaml.safe_dump(cfg, open(self.cfg_file, 'w'), default_flow_style=None)
        urdf = rospy.get_param('robot_description')
        rospy.set_param('/robot_description', base.tbai_urdf(urdf) if self.tf_guard is not None else urdf)
        rospy.set_param('/robot_name', base.TBAI_NAME)
        rospy.set_param('/tbai_config_path', self.cfg_file)
        self.library.waiting = {'tbai_controller'}
        self.pub_cmd = ScaledYaw(self.pub_cmd)
        rospy.loginfo('tbai: ANYmal D, learned blind policy, configuration in %s', self.work)

    def hold_spawn(self, pose):
        """keeps the inserted robot at `pose` in the stand pose (thread; until self.holding is False)"""
        m = ModelState(model_name=self.robot, reference_frame='world')
        m.pose.position.x, m.pose.position.y, m.pose.position.z = pose[:3]
        q = m.pose.orientation
        q.x, q.y, q.z, q.w = base.quaternion_rpy(*pose[3:])
        stand = [base.STAND[j[:2]][('HAA', 'HFE', 'KFE').index(j[3:])] for j in base.JOINTS]
        while self.holding and not rospy.is_shutdown():
            try:
                if self.get_state(self.robot, 'world').success:
                    self.set_state(m)
                    self.set_joints(model_name=self.robot, urdf_param_name='robot_description', joint_names=base.JOINTS,
                                    joint_positions=stand)
            except rospy.ServiceException:
                pass
            time.sleep(0.005)

    def let_go(self):
        """waits for the joint controller, then for STAND to be reached, and ends the hold"""
        controllers = rospy.ServiceProxy('controller_manager/list_controllers', ListControllers)
        while not rospy.is_shutdown():
            try:
                if any(c.name == 'tbai_joint_controller' and c.state == 'running' for c in controllers().controller):
                    break
            except rospy.ServiceException:
                pass
            time.sleep(0.1)
        self.pub_ctl.publish(String('STAND'))
        rospy.sleep(1.5)
        self.holding, self.started = False, True
        self.holder.join()
        p = self.pose()
        rospy.loginfo('tbai: %s let go at its start, t %.2f s, x %.2f y %.2f z %.3f, tilt %.1f deg', self.robot, rospy.get_time(),
                      p.position.x, p.position.y, p.position.z, self.tilt(p))

    def start_nodes(self):
        spawn = str(rospy.get_param('~spawn_pose', '')).split()
        if len(spawn) == 6 and not self.started and not self.holding:
            self.holding = True
            self.holder = threading.Thread(target=self.hold_spawn, args=([float(v) for v in spawn],), daemon=True)
            self.holder.start()
        self.ctl, self.fallback, self.commands = None, False, 0
        name = 'tbai_controller'
        log = open(os.path.join(self.work, name + '.log'), 'ab')
        p = subprocess.Popen([self.env_sh, self.env_dir, self.cfg_file, os.path.join(self.env_d, 'run.sh'),
                              os.path.join(self.env_d, 'ws/devel/lib/tbai_ros_bob/simple_blind'), '__name:=%s_%s' % (self.robot, name)],
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, preexec_fn=os.setsid)
        threading.Thread(target=self.read, args=(p, log, name), daemon=True).start()
        self.children.append(p)

    def wait_ready(self):
        self.pub_gait.get_num_connections = lambda: 2      # nobody takes a gait schedule here
        if not super().wait_ready():
            return False
        if self.holding:
            self.let_go()
        end, still, last = rospy.get_time() + 3.0, 0, None     # at most 3 s simulated
        while still < 5 and rospy.get_time() < end and not rospy.is_shutdown():
            p = self.pose()
            if p is not None:
                at = (p.position.x, p.position.y, p.position.z)
                still = still + 1 if last is not None and math.dist(at, last) < 0.005 else 0
                last = at
            rospy.sleep(0.1)
        return True

    def stand_up(self, x, y, z, yaw):
        if not self.started or self.falls or self.place_done:
            return super().stand_up(x, y, z, yaw)
        self.place_done = True      # the one attempt of the start: nothing is moved, the robot has to stand
        with self.lock:
            self.set('stand')
        end = rospy.get_time() + 4.0
        while rospy.get_time() < end:
            rospy.sleep(0.1)
            q = self.pose()
            if self.fallback or self.ctl != 'WBC' or self.tilt(q) > 20.0:
                rospy.logerr('tbai: %s does not stand at its start, t %.2f s, x %.2f y %.2f z %.2f, tilt %.0f deg', self.robot,
                             rospy.get_time(), q.position.x, q.position.y, q.position.z, self.tilt(q))
                return False
        with self.lock:
            self.set('standing')
        return True

    @staticmethod
    def tilt(p):
        return math.degrees(max(abs(a) for a in base.rpy(p.orientation)[:2]))

    def gait(self, schedule):
        """walking / standing: the policy or its hold (called with the gait of the state that is entered)"""
        if self.state in base.UP:      # not while standing up: stand_up asks for STAND itself
            self.pub_ctl.publish(String('BOB' if schedule is base.TROT else 'HOLD'))


class Controllers:
    """publisher of the controller asked for: 'WBC' is the base class's, there is none here (STAND stays)"""

    def __init__(self, publisher):
        self.publisher, self.get_num_connections = publisher, publisher.get_num_connections

    def publish(self, msg):
        if msg.data != 'WBC':
            self.publisher.publish(msg)


if __name__ == '__main__':
    rospy.init_node('tbai_supervisor')
    try:
        supervisor = SupervisorD()
        supervisor.pub_ctl = Controllers(supervisor.pub_ctl)
        supervisor.run()
    except rospy.ROSInterruptException:
        pass
