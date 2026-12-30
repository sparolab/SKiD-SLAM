"""mgg_link.LinkGate: delivery of MGGPlanner's graph messages (SKID_MGG_LINK)."""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
import mgg_link  # noqa: E402


class TestLinkGate(unittest.TestCase):
    def test_ideal_delivers_everything(self):
        g = mgg_link.LinkGate('ideal')
        self.assertEqual(g.decide('robot2', 0.0, 10 ** 7), (True, 'ideal'))

    def test_bad_mode(self):
        with self.assertRaises(ValueError):
            mgg_link.LinkGate('mesh')

    def test_relay_topics(self):
        # relay: the planner writes to skid_link_relay's outbox and reads only what the relay delivered
        self.assertEqual(mgg_link.outbox_topic('robot1'), '/robot1/skid/out/mgg_graph')
        self.assertEqual(mgg_link.source_topic('relay', 'robot2', 'robot1'), '/robot2/skid/link/robot1/mgg_graph')
        for robot, mate in (('robot1', 'robot2'), ('robot2', 'robot1')):
            topic = mgg_link.source_topic('relay', robot, mate)
            self.assertTrue(topic.startswith('/%s/skid/link/' % robot))   # nothing under the teammate's namespace
            self.assertNotIn('neighbour_graph_out', topic)
        self.assertEqual(mgg_link.source_topic('ideal', 'robot2', 'robot1'), '/robot1/neighbour_graph_out')
        self.assertEqual(mgg_link.source_topic('rssi', 'robot2', 'robot1'), '/robot1/neighbour_graph_out')
        with self.assertRaises(ValueError):
            mgg_link.source_topic('mesh', 'robot2', 'robot1')

    def test_rssi_threshold_and_age(self):
        g = mgg_link.LinkGate('rssi', min_dbm=-70.0, max_age_s=2.0)
        self.assertEqual(g.decide('robot2', 1.0, 100), (False, 'no_rssi'))
        g.observe('robot2', 10.0, -69.9)
        self.assertEqual(g.decide('robot2', 11.0, 100), (True, 'rssi_ok'))
        self.assertEqual(g.decide('robot2', 12.5, 100), (False, 'rssi_stale'))
        g.observe('robot2', 13.0, -70.1)
        self.assertEqual(g.decide('robot2', 13.0, 100), (False, 'rssi_low'))
        # directed and per sender
        self.assertEqual(g.decide('robot3', 13.0, 100), (False, 'no_rssi'))

    def test_budget(self):
        g = mgg_link.LinkGate('rssi', budget_bytes_per_s=100.0, window_s=10.0)  # 1000 B per 10 s
        g.observe('robot2', 0.0, -50.0)
        self.assertTrue(g.decide('robot2', 0.0, 600)[0])
        self.assertEqual(g.decide('robot2', 1.0, 600), (False, 'budget'))
        g.observe('robot2', 10.5, -50.0)
        self.assertTrue(g.decide('robot2', 10.5, 600)[0])


if __name__ == '__main__':
    unittest.main()
