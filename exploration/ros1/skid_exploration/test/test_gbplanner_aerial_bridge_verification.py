"""The merge server's verification drive in gbplanner_aerial_bridge.py (~merge_verification, SKID_MERGE_VERIFY=on
with the Commerge++ server): a drone that hovers in a hold is sent along a ground robot's track and comes back.
The bridge is the real one; around it stand a flight backend that flies straight to its goal and the server's own
path follower (common/active_merge, the one commergepp_verification.py uses), stepped by a clock. Needs rospy and the
workspace's messages to import the bridge; no ROS master.

    python3 -m pytest -p no:cacheprovider -s test_gbplanner_aerial_bridge_verification.py   (in this folder)
"""
import math
import os
import sys
import types

import pytest

sys.dont_write_bytecode = True
rospy = pytest.importorskip('rospy')
pytest.importorskip('skid_aerial_navigation.msg')
np = pytest.importorskip('numpy')
HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
sys.path.insert(0, os.path.join(HERE, *(['..'] * 4), 'common', 'active_merge', 'python'))
PathFollower = pytest.importorskip('active_merge.trajectory').PathFollower
import gbplanner_aerial_bridge as bridge  # noqa: E402
from geometry_msgs.msg import PointStamped, PoseStamped  # noqa: E402
from nav_msgs.msg import Path  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402

FRAME, DT, HOVER = 'robot1/map', 0.2, (0.0, 0.0, 3.1)
# A ground robot's track, 1 m between points as the server resamples it: 8 m east, a right angle, 5 m north, a
# U-turn of 1.5 m radius, 5 m south. Its heights are the ground robot's (the drone must not take them); the way to
# it starts at the hover point, as the server's path does.
TRACK = [(1.0 + i, 1.0, 0.5) for i in range(9)] + [(9.0, 2.0 + i, 0.5) for i in range(5)] + \
        [(10.5 - 1.5 * math.cos(a), 6.0 + 1.5 * math.sin(a), 0.5) for a in (0.6, 1.2, 1.9, 2.5)] + \
        [(12.0, 6.0 - i, 0.5) for i in range(6)]
DRIVE = [HOVER] + TRACK
BACK = TRACK[::-1] + [(0.9, -0.5, 3.1)]         # the return leg ends where the drone stood, as the server saw it


class Clock:
    t = 100.0


class Sink:
    """Stands in for rospy.Publisher / Subscriber / Timer / ServiceProxy."""
    made = {}

    def __init__(self, name='', *args, **kwargs):
        self.name, self.out, self.calls = name, [], 0
        if isinstance(name, str):
            Sink.made[name] = self

    def publish(self, message):
        self.out.append(message)

    def wait_for_service(self, timeout=None):
        return True

    def __call__(self, *args, **kwargs):
        self.calls += 1
        return types.SimpleNamespace(success=True, message='')


class Backend:
    """A flight backend that flies straight to its goal at 0.6 m/s. hop: a goal that comes during a flight is
    ignored. continuous: it is taken 1.0 s later (retarget_lead), from where the body then is."""

    def __init__(self, continuous):
        self.continuous, self.pose, self.goal = continuous, list(HOVER), None
        self.state, self.reason, self.pending, self.taken, self.held = 'HOLD', 'external_stop_hover', None, [], False

    def waypoint(self, message):
        goal = (message.point.x, message.point.y, message.point.z)
        if self.held or (self.goal is not None and math.dist(goal, self.goal) < 0.2):
            return
        if self.state == 'FLYING':
            if self.continuous and self.pending is None:
                self.pending = (goal, Clock.t + 1.0)
            return
        self.goal, self.state, self.reason = goal, 'FLYING', 'validated_fuel_trajectory'
        self.taken.append((goal, False))

    def advance(self):
        if self.state == 'FLYING' and self.pending is not None and Clock.t >= self.pending[1]:
            self.goal, self.pending = self.pending[0], None
            self.taken.append((self.goal, True))
        if self.state == 'FLYING':
            d, step = math.dist(self.pose, self.goal), 0.6 * DT
            if d <= step:
                self.pose, self.state, self.reason = list(self.goal), 'ARRIVED', 'measured_body_at_selected_goal'
                self.pending = None
            else:
                self.pose = [a + (b - a) * step / d for a, b in zip(self.pose, self.goal)]

    def status(self):
        s = types.SimpleNamespace(state=self.state, reason=self.reason, map_ready=True, ground_known=True,
                                  ground_height=0.0, agl=self.pose[2], body_state=bridge.FREE,
                                  header=types.SimpleNamespace(stamp=rospy.Time.from_sec(Clock.t)),
                                  body_position=types.SimpleNamespace(x=self.pose[0], y=self.pose[1], z=self.pose[2]))
        g = self.goal or self.pose
        s.requested_goal = types.SimpleNamespace(x=g[0], y=g[1], z=g[2])
        return s


class Scene:
    def __init__(self, monkeypatch, flight_mode, held=True, verification=True):
        Clock.t, Sink.made = 100.0, {}
        params = {'~robot': 'robot1', '~merge_verification': verification, '~flight_mode': flight_mode,
                  '~stop_planner_when_held': True, '~start_delay_s': 0.0}
        monkeypatch.setattr(rospy, 'get_param', lambda name, default=None: params.get(name, default))
        monkeypatch.setattr(rospy.Time, 'now', staticmethod(lambda: rospy.Time.from_sec(Clock.t)))
        monkeypatch.setattr(rospy, 'get_time', lambda: rospy.Time.from_sec(Clock.t).to_sec())
        for name in ('Publisher', 'Subscriber', 'ServiceProxy', 'Timer'):
            monkeypatch.setattr(rospy, name, Sink)
        self.b = bridge.AerialBridge()
        self.events = []
        self.b.event = lambda name, **fields: self.events.append((name, fields))
        self.free = True
        self.b.flyable = lambda candidates: ((tuple(candidates[0]), 0, False), 'free') if self.free else (None, 'states=0')
        self.backend = Backend(flight_mode == 'continuous')
        self.b.started = self.b.released = True
        self.b.first_odom = rospy.Time.from_sec(0.0)
        if held:                                     # hovering in the hold at the anchor, the planner stopped
            self.b.rf_hold = self.b.held_stopped = True
        self.follower = self.leg = self.dense = None
        self.offsets, self.heights, self.lead, self.legs = [], [], [], []

    def name(self, event):
        return [fields for name, fields in self.events if name == event]

    def send_path(self, points, leg, publish=True):
        if publish:
            path = Path()
            path.header.frame_id = FRAME
            for p in points:
                pose = PoseStamped()
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = p
                path.poses.append(pose)
            self.b.on_verification_path(path)
            self.dense = [tuple(a[k] + (b[k] - a[k]) * i / 20.0 for k in range(2))
                          for a, b in zip(points[:-1], points[1:]) for i in range(21)]
        self.follower, self.leg = PathFollower(np.asarray(points, dtype=float), 1.5, 4.0), leg
        self.legs.append((leg, Clock.t))

    def start(self, path=True):
        self.send_path(DRIVE, 'drive', publish=path)
        self.b.on_verification_active(Bool(data=True))

    def tick(self):
        """One 5 Hz period: the backend, then the server (its goal from where the body is), then the bridge."""
        Clock.t += DT
        way = Sink.made['/robot1/way_point_raw']
        for message in way.out:
            self.backend.waypoint(message)
        way.out = []
        self.backend.advance()
        pose = self.backend.pose
        if self.follower is not None:
            waypoint = self.follower.waypoint(np.asarray(pose))
            if waypoint is None and self.leg == 'drive' and self.dense is not None:
                self.send_path(BACK, 'back')                         # the stretch is driven: the way back, a new leg
                waypoint = self.follower.waypoint(np.asarray(pose))
            if waypoint is None:
                self.follower = None
                self.legs.append(('released', Clock.t))
                self.b.on_verification_active(Bool(data=False))
            else:
                goal = PointStamped()
                goal.header.frame_id = FRAME
                goal.point.x, goal.point.y, goal.point.z = waypoint[0], waypoint[1], pose[2]   # the server's 2-D goal
                self.b.on_verification_goal(goal)
                if self.dense is not None:
                    self.offsets.append(min(math.dist(pose[:2], q) for q in self.dense))
                    self.heights.append(pose[2])
                    if self.backend.goal is not None:
                        self.lead.append(math.dist(self.backend.goal[:2], waypoint[:2]))
        self.b.pose, self.b.pose_stamp = tuple(pose) + (0.0,), rospy.Time.from_sec(Clock.t)
        self.b.status = self.backend.status()
        self.b.step()

    def run(self, seconds, until=None):
        for _ in range(int(seconds / DT)):
            self.tick()
            if until is not None and until():
                return True
        return until is None


@pytest.mark.parametrize('flight_mode', ['continuous', 'hop'])
def test_a_hovering_drone_follows_the_track_and_returns_to_its_hover_point(monkeypatch, flight_mode):
    s = Scene(monkeypatch, flight_mode)
    s.run(2.0)
    assert not Sink.made['/robot1/way_point_raw'].out and not s.backend.taken       # held: nothing is sent
    s.start()
    assert s.run(400.0, lambda: bool(s.name('merge_verification_returned')))
    started, done = s.name('merge_verification'), s.name('merge_verification_done')
    assert len(started) == 1 and started[0]['held_at_anchor'] and started[0]['hover_point'] == [0.0, 0.0, 3.1]
    assert Sink.made['planner_control_interface/std_srvs/stop'].calls == 0          # PCI was stopped by the hold
    assert [leg for leg, _ in s.legs] == ['drive', 'back', 'released'] and len(done) == 1
    assert len(s.name('merge_verification_path')) == 2
    assert not s.name('merge_verification_unreachable') and not Sink.made['/robot1/merge_verification/feedback'].out
    # along the path: the body within the backend's body radius of it (0.55 m, and 0.12 m flown in one period), at
    # the height it hovered at, and no goal beyond the server's goal
    assert max(s.offsets) <= 0.55 + 0.12, max(s.offsets)
    assert done[0]['off_path_max_m'] <= 0.55 + 0.12
    assert max(abs(z - HOVER[2]) for z in s.heights) < 1e-6
    assert all(abs(goal[2] - HOVER[2]) < 1e-6 for goal, _ in s.backend.taken)
    goals = s.name('merge_verification_goal')
    assert all(g['on_path'] and g['to_server_goal_m'] >= -1e-6 for g in goals)
    if flight_mode == 'continuous':
        assert sum(1 for g in goals if g['in_flight']) > len(goals) / 2             # handed over in flight
    else:
        assert not any(g['in_flight'] for g in goals) and max(g['flight_m'] for g in goals) <= 3.0 + 0.11
    # the server released it within 1.5 m of where it stood; the bridge brings it to the hover point itself
    assert 0.35 < done[0]['from_hover_point_m'] <= 2.5 and done[0]['hover_point'] == [0.0, 0.0, 3.1]
    back = s.name('merge_verification_returned')
    assert len(back) == 1 and back[0]['reached'] and back[0]['from_hover_point_m'] < 0.35
    s.run(8.0)                                                                      # held again: nothing more
    assert math.dist(s.backend.pose, HOVER) < 0.01 and s.backend.state == 'ARRIVED'
    sent = len(s.backend.taken)
    s.run(5.0)
    assert len(s.backend.taken) == sent and s.b.held_stopped and s.b.started
    assert Sink.made['planner_control_interface/std_srvs/automatic_planning'].calls == 0
    length = sum(math.dist(a[:2], b[:2]) for a, b in zip(DRIVE[:-1], DRIVE[1:]))
    print('%s: off the path max %.2f m, mean %.2f m; drive leg %.1f m in %.0f s; %d goals, %d in flight'
          % (flight_mode, max(s.offsets), sum(s.offsets) / len(s.offsets), length, s.legs[1][1] - s.legs[0][1],
             len(goals), sum(1 for g in goals if g['in_flight'])))


def test_a_drone_taken_again_on_its_way_back_keeps_its_hover_point(monkeypatch):
    s = Scene(monkeypatch, 'continuous')
    s.start()
    assert s.run(400.0, lambda: bool(s.name('merge_verification_done')))
    s.tick()
    assert s.name('merge_verification_return_goal') and not s.name('merge_verification_returned')
    s.start()
    s.run(2.0)
    assert [e['hover_point'] for e in s.name('merge_verification')] == [[0.0, 0.0, 3.1]] * 2


def test_an_exploring_drone_is_taken_and_plans_again_afterwards(monkeypatch):
    s = Scene(monkeypatch, 'continuous', held=False)
    s.start()
    s.run(3.0)
    stop = Sink.made['planner_control_interface/std_srvs/stop']
    assert stop.calls == 1 and s.name('planner_stopped_on_hold')[0]['source'] == 'merge_verification'
    assert s.name('merge_verification')[0]['hover_point'] is None and s.backend.taken
    s.b.on_verification_active(Bool(data=False))                                    # joined: released at once
    s.follower = None
    s.run(3.0)
    assert len(s.name('merge_verification_done')) == 1 and not s.name('merge_verification_return_goal')
    assert Sink.made['planner_control_interface/std_srvs/automatic_planning'].calls == 1 and s.b.started
    assert stop.calls == 1


def test_no_point_observed_free_is_reported_once_as_unreachable(monkeypatch):
    s = Scene(monkeypatch, 'hop')
    s.free = False                                   # the backend has not observed the track free at this height
    s.start()
    s.run(5.0)
    feedback = Sink.made['/robot1/merge_verification/feedback']
    assert not feedback.out and len(s.name('merge_verification_goal_not_flown')) == 1
    s.run(3.0)                                       # reject_restart_s (6 s) is over
    assert [m.data for m in feedback.out] == ['unreachable'] and not s.backend.taken
    s.run(10.0)
    assert len(feedback.out) == 1                    # once per goal


def test_a_goal_the_backend_does_not_fly_is_reported_as_unreachable(monkeypatch):
    s = Scene(monkeypatch, 'continuous')
    s.backend.held = True                            # it refuses every flight
    s.start()
    s.run(5.0)
    feedback = Sink.made['/robot1/merge_verification/feedback']
    assert not feedback.out and len(s.name('merge_verification_goal')) == 1
    s.run(6.0)
    assert [m.data for m in feedback.out] == ['unreachable']
    assert s.name('merge_verification_unreachable')[0]['reason'].startswith('goal_not_flown')


def test_a_flight_the_backend_stopped_is_taken_up_again(monkeypatch):
    s = Scene(monkeypatch, 'continuous')
    s.start()
    s.run(6.0)
    s.backend.state, s.backend.reason, s.backend.goal, s.backend.pending = 'HOLD', 'stale_mid360_scan', None, None
    at = len(s.backend.taken)
    s.run(4.0)
    assert len(s.backend.taken) > at and s.backend.state == 'FLYING'
    assert not Sink.made['/robot1/merge_verification/feedback'].out


def test_a_drone_held_from_outside_is_not_sent_and_not_reported(monkeypatch):
    s = Scene(monkeypatch, 'continuous')
    s.b.final_stop = s.backend.held = True           # /<robot>/final_stop: the backend takes no goal
    s.start()
    s.run(10.0)
    assert not Sink.made['/robot1/merge_verification/feedback'].out and not s.backend.taken
    assert not Sink.made['/robot1/way_point_raw'].out and len(s.name('merge_verification_held_by_backend')) == 1
    s.b.final_stop = s.backend.held = False          # released: the drive goes on
    s.run(3.0)
    assert s.backend.taken and s.backend.state == 'FLYING'


def test_without_a_path_the_goals_lie_towards_the_servers_goal(monkeypatch):
    s = Scene(monkeypatch, 'hop')
    s.start(path=False)
    s.run(30.0)
    goals = s.name('merge_verification_goal')
    assert goals and not any(g['on_path'] for g in goals)
    assert all(abs(goal[2] - HOVER[2]) < 1e-6 for goal, _ in s.backend.taken)
    assert s.backend.pose[0] > 5.0                   # it advances along the track by the server's goals


def test_a_goal_in_another_frame_and_a_flag_without_goals_change_nothing(monkeypatch):
    s = Scene(monkeypatch, 'continuous')
    s.b.on_verification_active(Bool(data=True))
    goal = PointStamped()
    goal.header.frame_id = 'robot2/map'
    goal.point.x = 5.0
    s.b.on_verification_goal(goal)
    s.run(3.0)
    assert not s.events and not s.backend.taken


def test_the_bridge_without_the_setting_does_not_listen(monkeypatch):
    s = Scene(monkeypatch, 'continuous', verification=False)
    assert s.b.verification is None and '/robot1/merge_verification/goal' not in Sink.made
    s.run(2.0)
    assert not s.backend.taken


def test_the_farthest_point_a_straight_flight_reaches_on_the_path(monkeypatch):
    s = Scene(monkeypatch, 'hop')
    corner = [(0.1 * i, 0.0, 0.0) for i in range(31)] + [(3.0, 0.1 * i, 0.0) for i in range(1, 31)]
    assert s.b.chord_end(corner, (0.0, 0.0, 0.0), 0, 30) == 30                       # straight: all of it
    end = s.b.chord_end(corner, (0.0, 0.0, 0.0), 0, 60)                             # the corner is not cut by more
    a, b = (0.0, 0.0), corner[end][:2]                                              # than the body radius
    cut = abs((b[0] - a[0]) * (0.0 - a[1]) - (b[1] - a[1]) * (3.0 - a[0])) / math.dist(a, b)
    assert 30 < end < 60 and cut <= 0.55 < cut + 0.1
    # from 3 m beside the path: to the path first, not along it
    assert s.b.chord_end(corner, (1.0, 3.0, 0.0), 10, 30) <= 16
