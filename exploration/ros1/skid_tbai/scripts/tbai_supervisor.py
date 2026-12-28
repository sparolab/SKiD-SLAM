#!/usr/bin/env python3
"""Supervisor of the tbai locomotion controller for one simulated ANYmal C (SKID_ANYMAL_CONTROLLER=tbai).

tbai's two nodes (controller with whole-body control, MPC) come from an environment of their own
(exploration/scripts/setup_tbai.sh) and are started, watched and restarted here; this node itself is system ROS.

  start-up   nodes up -> robot set upright in its stand pose where it is -> STAND -> WBC (whole-body control,
             all four feet on the ground) -> standing; only then /<robot>/tbai/ready is true. The run starts then; if
             the robot does not stand at the first attempt, this node ends, and the run with it.
  commands   /<robot>/cmd_vel (Twist, as for the other controllers) -> tbai. tbai's trot steps on the spot when
             the command is zero, so the gait follows the command: a command that is not zero switches to the trot
             (walking), idle_stance_s without one switches back to standing on four feet (standing), where the body
             is still (the odometry's start-up gate needs a still IMU). No command for command_timeout_s counts
             as zero (tbai itself keeps the last command for ever).
  falls      a fall is: base roll or pitch beyond fall_deg, tbai leaving its whole-body controller on its own
             (it falls back to SIT when its QP fails), or one of its nodes dying. Every fall is counted, logged
             (ROS warning, /<robot>/tbai/falls, and one JSON line in fall_log if given) and then recovered: both
             nodes are restarted (after a fallback tbai cannot re-enter its whole-body controller: its stability
             flag is never reset) and the robot is set upright where it lies. tbai has no self-righting.
             A recovered fall is still a fall.
  placing    /<robot>/tbai/place (geometry_msgs/Pose; position z = ground height) sets the robot upright at that
             pose by the same procedure (used by the crossing test). Not counted as a fall.

The state tbai reads is the simulator's base state (skid_tbai state plugin): its own estimator loses contact
flags in Gazebo and diverges; the exploration stack takes its odometry from LiDAR-inertial odometry as before.
"""
import hashlib
import json
import math
import os
import re
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ElementTree

import genpy.dynamic
import rospy
import yaml
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import GetModelState, SetModelConfiguration, SetModelState
from geometry_msgs.msg import Pose, TransformStamped, Twist
from std_msgs.msg import String, UInt32
from std_srvs.srv import Empty
from tbai_ros_msgs.msg import JointCommandArray
from tf2_msgs.msg import TFMessage

JOINTS = ['LF_HAA', 'LF_HFE', 'LF_KFE', 'LH_HAA', 'LH_HFE', 'LH_KFE', 'RF_HAA', 'RF_HFE', 'RF_KFE', 'RH_HAA', 'RH_HFE', 'RH_KFE']
STAND = {'LF': (0.0, 0.4, -0.8), 'RF': (0.0, 0.4, -0.8), 'LH': (0.0, -0.4, 0.8), 'RH': (0.0, -0.4, 0.8)}   # tbai's stand pose
TROT = ([0.0, 0.35, 0.70], [9, 6])            # tbai gait.info: trot (LF+RH, RF+LH), 0.35 s each
STANCE = ([0.0, 0.5], [15])                   # tbai gait.info: stance
UP = ('standing', 'walking')
STAND_HEIGHT = 0.62                           # base above the ground when set down in the stand pose (stands at 0.54)
TBAI_NAME = 'anymal_c'                        # tbai's robot_name: prefix of its MPC topics, one of its built-in robots
ModeSchedule = genpy.dynamic.generate_dynamic(
    'tbai_ros_ocs2/mode_schedule', 'float64[] eventTimes\nint8[] modeSequence\n')['tbai_ros_ocs2/mode_schedule']


def rpy(q):
    return (math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)),
            math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))),
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


class LibraryWatch:
    """When tbai's two nodes have their model library. OCS2 generates and compiles it at the first start in a container
    (about a minute); each node prints one of these lines when it is through, with or without a robot in the simulator.
    No ROS in here (test/test_tbai_library_watch.py)."""
    LINES = {'tbai_controller': 'Fallback controller: ', 'tbai_mpc': 'Using SQP MPC'}

    def __init__(self):
        self.waiting = set(self.LINES)

    def line(self, node, text):
        """True once: with the line that completes both nodes."""
        if node not in self.waiting or self.LINES[node] not in text:
            return False
        self.waiting.discard(node)
        return not self.waiting


class CommandGate:
    """What of /<robot>/cmd_vel reaches tbai, and the gait that goes with it. No ROS in here
    (test/test_tbai_command_gate.py).

    step(now, state, command, command_time) -> (switch, command for tbai)
      command   (vx, vy, yaw rate) as last received at command_time
      switch    None, ('walking', TROT) or ('standing', STANCE): the state to enter and its gait schedule
    Zero goes out while the robot is not standing or walking, when the last command is older than timeout_s, and
    for gait_delay_s after the switch to the trot. idle_stance_s without a command that is not zero: back to the
    stance."""

    def __init__(self, timeout_s, idle_stance_s, gait_delay_s):
        self.timeout, self.idle_stance, self.gait_delay = timeout_s, idle_stance_s, gait_delay_s
        self.active_t, self.trot_t = -1e9, -1e9
        self.branch = ''   # logging only: which rule made the last output (pass, gait_delay, not_up:<state>, timeout,
                           # zero_input, idle_stance)

    def step(self, now, state, command, command_time):
        zero = (0.0, 0.0, 0.0)
        moving = state in UP and now - command_time <= self.timeout and max(abs(v) for v in command) > 1e-3
        if moving:
            self.active_t = now
            switch = None
            if state == 'standing':
                self.trot_t = now
                switch = ('walking', TROT)
            self.branch = 'pass' if now - self.trot_t >= self.gait_delay else 'gait_delay'
            return switch, (tuple(command) if now - self.trot_t >= self.gait_delay else zero)
        self.branch = ('not_up:' + state if state not in UP else 'timeout' if now - command_time > self.timeout
                       else 'zero_input')
        if state == 'walking' and now - self.active_t > self.idle_stance:
            self.branch = 'idle_stance'
            return ('standing', STANCE), zero
        return None, zero


# ---- SKID_TBAI_RESTART_TF_GUARD (~tf_guard, default off): the robot's fixed frames after a tbai (re)start
# tbai's controller publishes every fixed transform of /robot_description (the robot's own URDF, write_config) on
# /tf_static without a tf_prefix (QuadrupedTfPublisher::launchNode -> robot_state_publisher publishFixedTransforms("")).
# Our URDF names the LiDAR link with an absolute name, "/<robot>/velodyne" (official_scout_os1_64.urdf.xacro), which
# no prefix changes: tbai publishes base_link -> <robot>/velodyne, beside the robot's own robot_state_publisher's
# <robot>/base_link -> <robot>/velodyne. tf2 keeps one parent per static child, the one received last, and /tf_static
# is latched per publisher: a restarted tbai delivers its message to every listener at connection, after the robot's
# own, and <robot>/velodyne leaves the robot's tree in every running listener (seen in a run: art_height_mapping, 624-900 s,
# "not part of the same tree"; reproduced offline).
# The fix at the source: tbai gets the URDF with absolute link names made plain (tbai_urdf: "/robot2/velodyne" ->
# "robot2_velodyne"), so its unprefixed fixed transforms name none of the robot's frames (smoke12, run 12: the two
# parents of robot2/velodyne are on /tf_static from the start, so even a listener started later may lose the link).
# The guard stays as a backstop and should never act: the robot's own fixed transforms as its robot_state_publisher
# publishes them (fixed_transforms); every
# /tf_static message is watched (StaticTfGuard: the parent each of those children was given last); when one of them
# has another parent, the whole set is published again on /tf_static from a latched publisher of this node (the whole
# set in one message: a latched publisher keeps only its last message, so a message with part of the set would
# leave the rest to the order of delivery), which every running listener receives after tbai's. One log line each time.

def resolve_frame(prefix, name):
    """A URDF link name as robot_state_publisher names its frame with tf_prefix (tf::resolve): a name with a leading
    slash is absolute and only loses the slash; otherwise prefix/name (name without a prefix)."""
    if name.startswith('/'):
        return name.lstrip('/')
    prefix = prefix.strip('/')
    return prefix + '/' + name if prefix else name


def tbai_urdf(urdf):
    """The URDF for tbai (SKID_TBAI_RESTART_TF_GUARD, the fix at the source): every absolute link name ("/robot2/velodyne")
    made a plain one ("robot2_velodyne"), so the fixed transforms tbai publishes without a prefix name only frames
    that are not the robot's. Links, joints, inertia and their order are unchanged (the model library tbai generated
    for the robot's URDF stays valid; write_config keeps its name)."""
    return re.sub(r'(<(?:link\s+name|parent\s+link|child\s+link)\s*=\s*")/([^"]*)"',
                  lambda m: m.group(1) + m.group(2).replace('/', '_') + '"', urdf)


def quaternion_rpy(roll, pitch, yaw):
    """(x, y, z, w) of the URDF / KDL rotation Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr, cp, sp = math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def fixed_transforms(urdf, prefix):
    """{child: (parent, (x, y, z), (qx, qy, qz, qw))} of every fixed joint of the URDF text, with the frame names
    robot_state_publisher with tf_prefix = prefix gives them (what it publishes on /tf_static)."""
    out = {}
    for joint in ElementTree.fromstring(urdf).findall('joint'):
        if joint.get('type') != 'fixed':
            continue
        parent, child, origin = joint.find('parent'), joint.find('child'), joint.find('origin')
        xyz, rpy_ = (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
        if origin is not None:
            xyz = tuple(float(v) for v in (origin.get('xyz') or '0 0 0').split())
            rpy_ = tuple(float(v) for v in (origin.get('rpy') or '0 0 0').split())
        out[resolve_frame(prefix, child.get('link'))] = (resolve_frame(prefix, parent.get('link')), xyz,
                                                         quaternion_rpy(*rpy_))
    return out


class StaticTfGuard:
    """Which of the robot's fixed frames another /tf_static publisher has given another parent. No ROS in here
    (test/test_tbai_tf_guard.py). expected: fixed_transforms(); observe() every (parent, child) received on /tf_static,
    in the order received; broken(): [(child, expected parent, parent received last or None)]."""

    def __init__(self, expected):
        self.expected = dict(expected)
        self.parent = {}

    def observe(self, parent, child):
        child = child.lstrip('/')
        if child in self.expected:
            self.parent[child] = parent.lstrip('/')

    def broken(self):
        return [(c, e[0], self.parent.get(c)) for c, e in sorted(self.expected.items())
                if self.parent.get(c) != e[0]]

    def seen_all(self):
        return all(c in self.parent for c in self.expected)


class TfGuardNode:
    """The guard on ROS: watches /tf_static and republishes the robot's fixed set when it is broken (check())."""

    def __init__(self, robot, urdf, min_gap_s=5.0):
        self.robot, self.min_gap_s = robot, min_gap_s
        self.guard = StaticTfGuard(fixed_transforms(urdf, robot))
        self.lock = threading.Lock()
        self.acted, self.last_act = 0, -1e9
        self.pub = rospy.Publisher('/tf_static', TFMessage, queue_size=1, latch=True)
        rospy.Subscriber('/tf_static', TFMessage, self.on_static, queue_size=50)

    def on_static(self, msg):
        with self.lock:
            for t in msg.transforms:
                self.guard.observe(t.header.frame_id, t.child_frame_id)

    def check(self, why):
        """Republish the set if a frame of it has another parent (a frame not received yet does not count: the robot's
        own robot_state_publisher may not have started). Returns True when it acted."""
        now = rospy.get_time()
        with self.lock:
            broken = [b for b in self.guard.broken() if b[2] is not None]
            if not broken or now - self.last_act < self.min_gap_s:
                return False
            self.last_act = now
            self.acted += 1
        msg, stamp = TFMessage(), rospy.Time.now()
        for child, (parent, xyz, q) in sorted(self.guard.expected.items()):
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
            (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z,
             t.transform.rotation.w) = q
            msg.transforms.append(t)
        self.pub.publish(msg)
        rospy.logwarn('tbai_supervisor tf_guard %s', json.dumps({
            'event': 'tf_guard', 'sim_s': round(now, 2), 'robot': self.robot, 'why': why, 'n': self.acted,
            'reparented': [{'child': c, 'expected_parent': e, 'parent': p} for c, e, p in broken],
            'republished': len(msg.transforms)}))
        return True


class Supervisor:
    def __init__(self):
        self.robot = rospy.get_param('~robot')
        self.ns = '/' + self.robot
        self.env_dir = rospy.get_param('~env_dir', '/opt/tbai')
        self.fall_deg = float(rospy.get_param('~fall_deg', 45.0))
        self.gate = CommandGate(
            float(rospy.get_param('~command_timeout_s', 0.5)),
            float(rospy.get_param('~idle_stance_s', 1.0)),      # zero command this long: back to stance
            float(rospy.get_param('~gait_delay_s', 0.2)))       # trot switched on this long before the command is passed on
        self.fall_log = str(rospy.get_param('~fall_log', '-'))
        self.fall_log = '' if self.fall_log in ('-', 'None') else self.fall_log
        self.ready_timeout = float(rospy.get_param('~ready_timeout_s', 1500.0))   # wall; the first start compiles for minutes
        self.work = '/tmp/skid_tbai/%s_%s' % (os.environ.get('ROS_MASTER_URI', '').rsplit(':', 1)[-1].strip('/') or 'x', self.robot)
        os.makedirs(self.work, exist_ok=True)
        self.env_sh = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'tbai_env.sh')
        self.children, self.falls, self.state = [], 0, 'boot'
        self.ctl, self.fallback, self.commands = None, False, 0
        self.cmd, self.cmd_t, self.last_good, self.place_request = Twist(), -1e9, None, None
        # logging only (~zero_source_log, default true): when tbai gets zero while the last command was not zero, one
        # rosout warn per zero_hold_s: "tbai_supervisor zero <json>" with the gate's branch and the command's publisher
        self.zero_log = bool(rospy.get_param('~zero_source_log', True))
        self.zero_logged, self.cmd_caller = -1e9, '?'
        self.lock = threading.Lock()
        # SKID_TBAI_RESTART_TF_GUARD (~tf_guard, default false = as before): see TfGuardNode; checked after every
        # (re)start of the tbai nodes and every tf_guard_period_s
        self.tf_guard = None
        if bool(rospy.get_param('~tf_guard', False)):
            self.tf_guard = TfGuardNode(self.robot, rospy.get_param('robot_description'))
        self.tf_guard_period = float(rospy.get_param('~tf_guard_period_s', 1.0))
        self.tf_guard_t = -1e9
        self.pub_status = rospy.Publisher('tbai/status', String, queue_size=1, latch=True)
        self.pub_falls = rospy.Publisher('tbai/falls', UInt32, queue_size=1, latch=True)
        self.pub_ctl = rospy.Publisher('tbai/change_controller', String, queue_size=2)
        self.pub_cmd = rospy.Publisher('tbai/cmd_vel', Twist, queue_size=2)
        self.pub_gait = rospy.Publisher('/%s_mpc_mode_schedule' % TBAI_NAME, ModeSchedule, queue_size=1, latch=True)
        self.pub_falls.publish(UInt32(0))
        rospy.set_param('tbai/ready', False)
        rospy.set_param('tbai/library_ready', False)   # the spawner waits for it before it inserts the robots
        self.library = LibraryWatch()
        rospy.Subscriber('cmd_vel', Twist, self.on_cmd, queue_size=2)
        rospy.Subscriber('tbai/place', Pose, self.on_place, queue_size=1)
        for s in ('get_model_state', 'set_model_state', 'set_model_configuration', 'pause_physics', 'unpause_physics'):
            rospy.wait_for_service('/gazebo/' + s)
        self.get_state = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
        self.set_state = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
        self.set_joints = rospy.ServiceProxy('/gazebo/set_model_configuration', SetModelConfiguration)
        self.pause = rospy.ServiceProxy('/gazebo/pause_physics', Empty)
        self.unpause = rospy.ServiceProxy('/gazebo/unpause_physics', Empty)
        self.write_config()
        rospy.Timer(rospy.Duration(0.05), self.relay)
        rospy.on_shutdown(self.stop_nodes)

    # ---- configuration of the tbai nodes: upstream's files, with our topics, the simulator state and our model
    def write_config(self):
        up = os.path.join(self.env_dir, 'ws/src/tbai_ros/tbai_ros_mpc/config/anymal_c/blind')
        if not os.path.isdir(up):
            rospy.logfatal('tbai: no tbai environment in %s (exploration/scripts/setup_tbai.sh; SKID_TBAI_ENV)', self.env_dir)
            raise SystemExit(2)
        urdf = rospy.get_param('robot_description')
        cfg = yaml.safe_load(open(os.path.join(up, 'default_config_anymal_c.yaml')))
        cfg.update(robot_name=TBAI_NAME, joint_names=JOINTS, base_name='base', state_topic=self.ns + '/tbai/state',
                   command_topic=self.ns + '/tbai/command', change_controller_topic=self.ns + '/tbai/change_controller',
                   estimator_type='ground_truth')
        cfg['reference_generator']['type'] = 'twist'
        cfg['reference_generator']['twist']['topic'] = self.ns + '/tbai/cmd_vel'
        self.cfg_file = os.path.join(self.work, 'tbai.yaml')
        yaml.safe_dump(cfg, open(self.cfg_file, 'w'), default_flow_style=None)
        # the generated model libraries are cached by name only: the name carries the model's hash
        task = open(os.path.join(up, 'task.info')).read()
        tag = 'hx_' + hashlib.sha1((urdf + task).encode()).hexdigest()[:10]
        task, n = re.subn(r'(\n\s*robotName\s+)\S+', r'\g<1>' + tag, task, count=1)
        if n != 1:
            rospy.logfatal('tbai: task.info has no robotName line')
            raise SystemExit(2)
        open(os.path.join(self.work, 'task.info'), 'w').write(task)
        files = dict(task_settings_file=os.path.join(self.work, 'task.info'))
        for key, name in (('sqp_settings_file', 'sqp.info'), ('frame_declaration_file', 'frame_declarations.info'),
                          ('target_command_config_file', 'targetCommand.info'), ('controller_config_file', 'controllers.info'),
                          ('gait_file', 'gait.info')):
            files[key] = os.path.join(up, name)
        # tbai reads these by absolute name: one tbai robot per ROS master. SKID_TBAI_RESTART_TF_GUARD: tbai gets the
        # URDF without absolute link names (tbai_urdf; the library name above stays the one of the robot's URDF)
        rospy.set_param('/robot_description', tbai_urdf(urdf) if self.tf_guard is not None else urdf)
        rospy.set_param('/robot_name', TBAI_NAME)
        rospy.set_param('/tbai_config_path', self.cfg_file)
        for key, value in files.items():
            rospy.set_param('/' + key, value)
        rospy.loginfo('tbai: configuration in %s, model library %s', self.work, tag)

    # ---- the two tbai nodes
    def start_nodes(self):
        self.ctl, self.fallback, self.commands = None, False, 0
        for binary, name in (('simple_blind', 'tbai_controller'), ('quadruped_mpc_node', 'tbai_mpc')):
            log = open(os.path.join(self.work, name + '.log'), 'ab')
            p = subprocess.Popen([self.env_sh, self.env_dir, self.cfg_file,
                                  os.path.join(self.env_dir, 'ws/devel/lib/tbai_ros_mpc', binary), '__name:=%s_%s' % (self.robot, name)],
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT, preexec_fn=os.setsid)
            threading.Thread(target=self.read, args=(p, log, name), daemon=True).start()
            self.children.append(p)

    def read(self, p, log, name):
        for raw in iter(p.stdout.readline, b''):
            log.write(raw)
            log.flush()
            line = raw.decode(errors='replace')
            m = re.search(r'Controller changed to (\w+)', line)
            if m:
                self.ctl = m.group(1)
            if 'switching to fallback controller' in line:
                self.fallback = True
            if self.library.line(name, line):
                rospy.set_param('tbai/library_ready', True)
                rospy.loginfo('tbai: the model library is ready')
        log.close()

    def stop_nodes(self):
        for p in self.children:
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGINT)
                except OSError:
                    pass
        end = time.time() + 3.0
        for p in self.children:
            while p.poll() is None and time.time() < end:
                time.sleep(0.05)
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except OSError:
                    pass
        self.children = []

    def wait_ready(self):
        """the controller publishes joint commands once its MPC interface is built (minutes on the first start)"""
        got = threading.Event()
        sub = rospy.Subscriber('tbai/command', JointCommandArray, lambda m: got.set(), queue_size=1)
        t0 = time.time()
        while not got.is_set() and not rospy.is_shutdown():
            if time.time() - t0 > self.ready_timeout or any(p.poll() is not None for p in self.children):
                sub.unregister()
                return False
            time.sleep(0.2)
        sub.unregister()
        while (self.pub_ctl.get_num_connections() < 1 or self.pub_gait.get_num_connections() < 2) and time.time() - t0 < self.ready_timeout:
            time.sleep(0.1)
        rospy.loginfo('tbai: nodes ready after %.1f s', time.time() - t0)
        return True

    # ---- commands
    def on_cmd(self, msg):
        self.cmd, self.cmd_t = msg, rospy.get_time()
        self.cmd_caller = getattr(msg, '_connection_header', {}).get('callerid', '?')

    def on_place(self, msg):
        self.place_request = msg

    def gait(self, schedule):
        g = ModeSchedule()
        g.eventTimes, g.modeSequence = schedule
        self.pub_gait.publish(g)

    def relay(self, _event):
        out, c = Twist(), self.cmd
        with self.lock:
            switch, (out.linear.x, out.linear.y, out.angular.z) = self.gate.step(
                rospy.get_time(), self.state, (c.linear.x, c.linear.y, c.angular.z), self.cmd_t)
            if switch:
                self.gait(switch[1])
                self.set(switch[0])
        self.pub_cmd.publish(out)
        if self.zero_log and self.gate.branch not in ('pass', 'gait_delay', 'zero_input', 'idle_stance') \
                and max(abs(c.linear.x), abs(c.linear.y), abs(c.angular.z)) > 1e-3:
            now = rospy.get_time()
            if now - self.zero_logged >= 5.0:
                self.zero_logged = now
                rospy.logwarn('tbai_supervisor zero %s', json.dumps({
                    'event': 'tbai_zero', 'sim_s': round(now, 2), 'robot': self.robot, 'branch': self.gate.branch,
                    'state': self.state, 'cmd': [round(c.linear.x, 3), round(c.linear.y, 3), round(c.angular.z, 3)],
                    'cmd_age_s': round(now - self.cmd_t, 2), 'cmd_callerid': self.cmd_caller}))

    def set(self, state):
        ready = (state in UP, self.state in UP)
        self.state = state
        self.pub_status.publish(String(state))
        if ready[0] != ready[1] or state == 'boot':
            rospy.set_param('tbai/ready', ready[0])

    def pose(self):
        r = self.get_state(self.robot, 'world')
        return r.pose if r.success else None

    # ---- upright in the stand pose at (x, y, z of the base, yaw), then STAND -> WBC (stance)
    def stand_up(self, x, y, z, yaw):
        with self.lock:
            self.set('place')
        m = ModelState()
        m.model_name, m.reference_frame = self.robot, 'world'
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
        m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.pause()
        try:
            self.set_state(m)
            self.set_joints(model_name=self.robot, urdf_param_name='robot_description', joint_names=JOINTS,
                            joint_positions=[STAND[j[:2]][('HAA', 'HFE', 'KFE').index(j[3:])] for j in JOINTS])
            self.pub_ctl.publish(String('STAND'))
        finally:
            self.unpause()
        rospy.sleep(0.2)
        self.set('stand')
        self.pub_ctl.publish(String('STAND'))
        rospy.sleep(4.0)
        self.set('wbc')
        self.pub_ctl.publish(String('WBC'))
        self.gait(STANCE)
        rospy.sleep(3.0)
        p = self.pose()
        r, pt, _ = rpy(p.orientation)
        if self.fallback or self.ctl != 'WBC' or max(abs(r), abs(pt)) > math.radians(self.fall_deg):
            return False
        with self.lock:
            self.set('standing')
        return True

    def bring_up(self, target=None, first=False):
        """restart the nodes and stand up at target (x, y, ground z, yaw) or where the robot is; retried until it stands.
        first (the start of the run): one attempt; a robot that had to be reset would not be a clean start"""
        attempt = 0
        while not rospy.is_shutdown():
            attempt += 1
            with self.lock:
                self.set('boot')
            self.stop_nodes()
            self.start_nodes()
            if not self.wait_ready():
                rospy.logerr('tbai: nodes not ready (attempt %d); see %s', attempt, self.work)
                rospy.sleep(1.0)
                continue
            rospy.sleep(0.5)
            p = self.pose()
            if target is not None:
                x, y, z, yaw = target[0], target[1], target[2] + STAND_HEIGHT, target[3]
            else:
                g = self.last_good
                near = g is not None and math.hypot(p.position.x - g[0], p.position.y - g[1]) < 1.0
                # where it stood upright last if it lies near that place, otherwise from where it lies now
                z = g[2] + 0.06 if near else p.position.z + 0.45
                yaw = g[3] if g is not None else rpy(p.orientation)[2]
                x, y = p.position.x, p.position.y
            if self.stand_up(x, y, z, yaw):
                if self.tf_guard is not None:
                    self.tf_guard.check('start' if self.falls == 0 and target is None else 'restart')
                return
            if first:
                rospy.logfatal('tbai: %s did not stand up at the start (controller %s): the run ends', self.robot, self.ctl)
                raise SystemExit(1)
            rospy.logwarn('tbai: did not reach standing (attempt %d, controller %s)', attempt, self.ctl)

    def fall(self, why, p):
        self.falls += 1
        with self.lock:
            self.set('fall')
        r, pt, yw = rpy(p.orientation)
        row = dict(event='fall', robot=self.robot, n=self.falls, t=round(rospy.get_time(), 2), why=why,
                   x=round(p.position.x, 2), y=round(p.position.y, 2), z=round(p.position.z, 2),
                   roll_deg=round(math.degrees(r), 1), pitch_deg=round(math.degrees(pt), 1))
        rospy.logwarn('tbai FALL %s', json.dumps(row))
        self.pub_falls.publish(UInt32(self.falls))
        if self.fall_log:
            with open(self.fall_log, 'a') as f:
                f.write(json.dumps(row) + '\n')

    def run(self):
        self.bring_up(first=True)
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            rate.sleep()
            if self.place_request is not None:
                q, self.place_request = self.place_request, None
                self.last_good = None
                self.bring_up((q.position.x, q.position.y, q.position.z, rpy(q.orientation)[2]))
                continue
            if self.tf_guard is not None and time.time() - self.tf_guard_t >= self.tf_guard_period:
                self.tf_guard_t = time.time()
                self.tf_guard.check('check')
            p = self.pose()
            if p is None:
                continue
            r, pt, yw = rpy(p.orientation)
            why = None
            if max(abs(r), abs(pt)) > math.radians(self.fall_deg):
                why = 'tilt'
            elif self.fallback or self.ctl != 'WBC':
                why = 'controller_fallback'
            elif any(c.poll() is not None for c in self.children):
                why = 'node_died'
            if why:
                self.fall(why, p)
                rospy.sleep(1.0)
                self.bring_up()
            elif max(abs(r), abs(pt)) < math.radians(20.0):
                self.last_good = (p.position.x, p.position.y, p.position.z, yw)


if __name__ == '__main__':
    rospy.init_node('tbai_supervisor')
    try:
        Supervisor().run()
    except rospy.ROSInterruptException:
        pass
