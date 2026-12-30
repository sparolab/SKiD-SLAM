#!/usr/bin/env python3
"""merge.test: the merge stage as a node between two stand-in robots.

World: a straight corridor, 1 m per place along x of robot1's map; robot2's map is turned and shifted against it.
robot1 has driven places 0..149. robot2 comes from elsewhere and enters the corridor at place 60.
  1  after 25 m in the corridor a sequence is matched, the scans of its region are asked for (robot2's over the link
     records, robot1's from its own keyframe node with every identity field), registered, and since the inner
     connection is below the threshold nothing is merged: ActiveMerge drives one robot.
  2  robot2 drives on along the corridor; the sequence grows, and the merge's transform is given out: robot1's map
     <- robot2's map, as the two maps were set up.
"""
import os
import sys
import threading
import unittest

import numpy as np
import rospy
import rostest
from geometry_msgs.msg import Point32, TransformStamped
from sensor_msgs import point_cloud2
from std_msgs.msg import Header, UInt8MultiArray

from skid_msgs.msg import CommergeDescriptor, CommergeScanRequest, CommergeScanResponse
from skid_muitare import agent
from skid_muitare.merge import wire
from skid_muitare.msg import ActiveMerge, AgentState

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, 'merge'))
sys.path.insert(0, os.path.join(HERE, '..', 'thirdparty', 'Commerge', 'python'))
from test_sequence import WORLD, observe  # noqa: E402

T_AB = np.eye(4)                                   # robot1's map <- robot2's map
T_AB[:2, :2] = [[np.cos(0.4), -np.sin(0.4)], [np.sin(0.4), np.cos(0.4)]]
T_AB[:3, 3] = [30.0, -8.0, 0.5]
T_BA = np.linalg.inv(T_AB)
# 396 points beside the corridor, each at least 5 m from its axis and 1.4 m from the next
LANDMARKS = np.array([[x, y, 1.0] for x in np.arange(-10.0, 254.0, 4.0) for y in (-9.0, -7.0, -5.0, 5.0, 7.0, 9.0)])
LANDMARKS += np.random.RandomState(5).uniform(-0.3, 0.3, LANDMARKS.shape)


def pose(place, robot):
    X = np.eye(4)
    X[0, 3] = float(place)
    return X if robot == 'robot1' else T_BA @ X


def scan(place):
    """Every landmark in the sensor frame of a keyframe at this place (the sensor frames of both robots agree)."""
    return LANDMARKS - [float(place), 0.0, 0.0]


class MergeNode(unittest.TestCase):
    def setUp(self):
        self.lock = threading.Lock()
        self.places = {'robot1': {}, 'robot2': {}}             # keyframe id -> place
        self.merges, self.words, self.own_requests, self.link_requests = [], {'robot1': [], 'robot2': []}, [], []
        self.kf = {r: rospy.Publisher(agent.keyframe_topic(r, 'robot1', 'ideal'), UInt8MultiArray, queue_size=400) for r in self.places}
        self.state = {r: rospy.Publisher(agent.state_topic(r, 'robot1', 'ideal', True), AgentState, queue_size=2) for r in self.places}
        self.descriptors = rospy.Publisher('/robot1/commergepp/descriptors_out', CommergeDescriptor, queue_size=400)
        self.own_scans = rospy.Publisher('/robot1/skid/scan_resp', CommergeScanResponse, queue_size=50)
        self.link_scans = rospy.Publisher(agent.scan_response_topic('robot2', 'robot1', 'ideal'), UInt8MultiArray, queue_size=50)
        rospy.Subscriber('/robot1/skid/scan_req', CommergeScanRequest, self.on_own_request, queue_size=50)
        rospy.Subscriber(agent.scan_request_topic('robot2', 'robot1', 'ideal'), UInt8MultiArray, self.on_link_request, queue_size=50)
        rospy.Subscriber('/robot1/muitare/merge', TransformStamped, self.merges.append, queue_size=10)
        for r in self.places:
            rospy.Subscriber(agent.active_topic(r, 'robot1', 'ideal', False), ActiveMerge, self.words[r].append, queue_size=10)
        self.wait(lambda: self.kf['robot2'].get_num_connections() and self.descriptors.get_num_connections()
                  and self.state['robot2'].get_num_connections() and self.own_scans.get_num_connections(), 30.0, 'the node')

    def wait(self, done, seconds, what):
        end = rospy.get_time() + seconds
        while not done():
            self.assertLess(rospy.get_time(), end, 'no %s within %.0f s' % (what, seconds))
            rospy.sleep(0.05)

    # the two robots
    def on_own_request(self, q):
        self.own_requests.append(q)
        answer = CommergeScanResponse(request_id=q.request_id, robot_id='robot1', keyframe_id=q.target_keyframe_id)
        place = self.places['robot1'].get(q.target_keyframe_id)
        identity = (q.target_robot_id, q.target_map_frame, q.target_sensor_frame, q.target_origin_epoch,
                    q.target_origin_source_stamp.to_sec(), q.target_pose_reference_mode, q.target_source_stamp.to_sec())
        answer.available = place is not None and identity == ('robot1', 'robot1/map', 'robot1/velodyne', 7, 3.0, 'local_origin',
                                                              100.0 + q.target_keyframe_id)
        if answer.available:
            answer.cloud = point_cloud2.create_cloud_xyz32(Header(frame_id='robot1/velodyne'), scan(place).tolist())
        self.own_scans.publish(answer)

    def on_link_request(self, msg):
        data = bytes(msg.data)
        self.assertEqual(data[:2], b'Q\x01')
        ident = int.from_bytes(data[2:10], 'little')
        self.link_requests.append(ident)
        place = self.places['robot2'].get(ident)
        self.link_scans.publish(UInt8MultiArray(data=wire.encode_scan_response(ident, None if place is None else scan(place))))

    def drive(self, robot, places, seed):
        descriptors = observe(np.asarray(places), WORLD, seed)
        for place, d in zip(places, descriptors):
            ident = len(self.places[robot]) + 1
            self.places[robot][ident] = place
            if robot == 'robot1':
                own = CommergeDescriptor(robot_id=robot, keyframe_id=ident, local_map_frame='robot1/map', sensor_frame='robot1/velodyne',
                                         origin_epoch=7, pose_reference_mode='local_origin')
                own.origin_source_stamp, own.source_stamp = rospy.Time.from_sec(3.0), rospy.Time.from_sec(100.0 + ident)
                self.descriptors.publish(own)
            self.kf[robot].publish(UInt8MultiArray(data=wire.encode_keyframe(robot, ident, 100.0 + ident, pose(place, robot), d,
                                                                             frame=robot + '/map', payload=b'\x00' * 9)))
            rospy.sleep(0.004)
        at = pose(places[-1], robot)[:3, 3]
        self.state[robot].publish(AgentState(robot=robot, position=Point32(*at)))

    def test_from_a_short_overlap_over_active_merge_to_the_merge(self):
        self.drive('robot1', list(range(0, 150)), 1)
        self.drive('robot2', list(range(500, 540)) + list(range(60, 85)), 2)
        # 1: a sequence, its scans, a registration, and no merge yet: one robot is driven
        self.wait(lambda: any(w.active for r in self.words for w in self.words[r]), 60.0, 'ActiveMerge word')
        self.assertEqual(self.merges, [])
        driven = [r for r in self.words if any(w.active for w in self.words[r])]
        self.assertEqual(driven, ['robot2'])                    # it stands at the overlap; robot1 is 65 m from it
        word = [w for w in self.words['robot2'] if w.active][-1]
        self.assertIn(word.state, ('BACK_TO_OVERLAP', 'ACTIVE_MERGE'))
        target = T_AB @ [word.waypoint.x, word.waypoint.y, word.waypoint.z, 1.0]      # robot2's frame -> the corridor
        self.assertLess(abs(target[1]), 1.0, 'the waypoint is not on the corridor: %s' % target[:3])
        self.assertTrue(-1.0 <= target[0] <= 150.0)
        self.assertTrue(self.own_requests and self.link_requests)
        self.assertTrue(all(q.request_id >= 1 << 40 for q in self.own_requests))
        self.assertTrue(all(w.active is False for w in self.words['robot1']))
        self.assertLessEqual(len(set(self.link_requests)), 10)
        # 2: the driven robot goes on along the corridor (here: the test moves it), the sequence grows
        for start in range(85, 140, 5):
            self.drive('robot2', list(range(start, start + 5)), 20 + start)
            rospy.sleep(1.2)
            if self.merges:
                break
        self.wait(lambda: self.merges, 60.0, 'merge')
        merge = self.merges[0]
        self.assertEqual((merge.header.frame_id, merge.child_frame_id), ('robot1', 'robot2'))
        t, q = merge.transform.translation, merge.transform.rotation
        self.assertTrue(np.allclose([t.x, t.y, t.z], T_AB[:3, 3], atol=0.02), [t.x, t.y, t.z])
        self.assertTrue(np.allclose([q.x, q.y, q.z, q.w], [0.0, 0.0, np.sin(0.2), np.cos(0.2)], atol=1e-3), [q.x, q.y, q.z, q.w])
        # after the merge nobody is driven, and no scan more is asked for
        asked = len(self.own_requests) + len(self.link_requests)
        count = len(self.words['robot2'])
        self.wait(lambda: len(self.words['robot2']) >= count + 10, 20.0, 'words after the merge')
        self.assertTrue(all(not w.active for w in self.words['robot2'][count + 2:]))
        self.assertEqual(len(self.own_requests) + len(self.link_requests), asked)


if __name__ == '__main__':
    rospy.init_node('test_merge_node')
    rostest.rosrun('skid_muitare', 'merge_node', MergeNode)
