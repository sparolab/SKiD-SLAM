"""ROS-free execution of real callback guards with explicitly synthetic states."""
import copy
from collections import defaultdict
import importlib.util
import io
from pathlib import Path
import sys
import threading
from types import SimpleNamespace as NS
import unittest
from unittest import mock

import yaml

from skid_rf_sim.ipc_contract import (
    ContractError, FixedSourceModelGuard, LatestSnapshotBuffer, SimulationClockGuard,
    configured_radios)

PACKAGE = Path(__file__).resolve().parents[1]


class NodeCallbackTests(unittest.TestCase):
    def node(self):
        self.stamp_ns = 1000000000
        stamp = NS(to_nsec=lambda: self.stamp_ns, to_sec=lambda: self.stamp_ns / 1e9)
        fake = {
            'rospy': NS(Time=NS(now=lambda: stamp)),
            'gazebo_msgs.msg': NS(ModelStates=object),
            'geometry_msgs.msg': NS(Point=object),
            'visualization_msgs.msg': NS(Marker=object, MarkerArray=object),
            'skid_rf_sim.msg': NS(SionnaLinkObservation=object,
                                              SionnaObservationStatus=object),
        }
        spec = importlib.util.spec_from_file_location('sionna_actual_node_contract_test',
                                                      PACKAGE / 'scripts/sionna_observation_node.py')
        module = importlib.util.module_from_spec(spec)
        with mock.patch.dict(sys.modules, fake):
            spec.loader.exec_module(module)
        node = module.ObservationNode.__new__(module.ObservationNode)
        node.config = yaml.safe_load((PACKAGE / 'config/campus_fixed_anchor_three.yaml').read_text())
        # Explicit synthetic flat fixture; the old flat config was retired.
        node.config.update(scenario='flat_fixed_anchor', active_robot_ids=['robot1', 'robot2'],
                           scene_bounds=dict(minimum=[-200., -200., -1.],
                                             maximum=[200., 200., 20.], validation_margin_m=2.))
        node.config['radios']['anchor_1'].update(
            fixed_position=[0., 0., 2.],
            installation=dict(floor_world_z_m=0., height_above_floor_m=2.))
        (node.radio_ids, node.fixed_radio_ids, node.mobile_radio_ids,
         node.radio_source_types) = configured_radios(node.config)
        node.fixed_model_guard = FixedSourceModelGuard(node.config, node.fixed_radio_ids)
        node.lock = threading.RLock()
        node.condition = threading.Condition(node.lock)
        node.clock_guard = SimulationClockGuard()
        node.latest = LatestSnapshotBuffer()
        node.last_created_stamp_ns = None
        node.period_ns = 200000000
        node.max_ipc_bytes = 65536
        node.next_snapshot_id = 1
        node.counters = defaultdict(int)
        node.last_metrics = {}
        node.snapshot_log = io.StringIO()
        node.worker_busy = True
        node.link_publisher = mock.Mock()
        return node

    def states(self):
        def pose(x, y, z):
            return NS(position=NS(x=x, y=y, z=z), orientation=NS(x=0., y=0., z=0., w=1.))
        return NS(name=['robot2', 'anchor_1', 'robot1'],
                  pose=[pose(140., 0., .3), pose(0., 0., 2.), pose(-140., 0., .3)])

    def test_default_distance_model_ignores_missing_rf_assets_and_cuda_override(self):
        node = self.node()
        node.config.update(scenario='flat_fixed_anchor',
                           scene_path='/missing/rf.xml', scene_metadata_path='/missing/rf.json',
                           worker_python='/missing/sionna/python',
                           worker_script=str(PACKAGE / 'scripts/sionna_rt_worker.py'))
        with mock.patch.dict('os.environ', {'SKID_SIONNA_BACKEND': 'cuda_ad_mono_polarized'}):
            node._validate_configuration()
        self.assertEqual(node.config['propagation_model'], 'distance_only')
        self.assertEqual(node.config['backend'], 'distance_only')
        self.assertEqual(node.config['worker_python'], sys.executable)
        self.assertEqual(node.config['scene_id'], 'flat_fixed_anchor_distance_only')
        self.assertTrue(node.config['config_id'].endswith(':distance_only_fspl_v1'))
        self.assertEqual(node._init_message()['propagation_model'], 'distance_only')

    def test_removed_rt_model_is_refused_by_name(self):
        # sionna_rt selected ray tracing until it was removed; with every file there it is still refused.
        node = self.node()
        node.config.update(propagation_model='sionna_rt', scenario='flat_fixed_anchor',
                           scene_path=__file__, scene_metadata_path=__file__, worker_python=sys.executable,
                           worker_script=str(PACKAGE / 'scripts/sionna_rt_worker.py'))
        with self.assertRaisesRegex(ContractError, 'unsupported RF propagation_model: sionna_rt'):
            node._validate_configuration()

    def test_real_callback_creates_independent_mobile_snapshot(self):
        node = self.node()
        node._model_states(self.states())
        snapshot = node.latest.pop()
        self.assertEqual(node.counters['snapshots_created'], 1)
        self.assertEqual([row['id'] for row in snapshot['radios']], ['anchor_1', 'robot1', 'robot2'])
        self.assertEqual(snapshot['radios'][1]['position'], [-140., 0., 1.1])
        self.assertEqual(snapshot['radios'][2]['position'], [140., 0., 1.1])

    def test_real_callback_waits_for_missing_mobile_model(self):
        node = self.node()
        states = self.states()
        states.name[-1] = 'missing_robot1'
        node._model_states(states)
        self.assertFalse(node.latest.has_value())
        self.assertEqual(node.last_metrics['last_status'], 'WAITING_FOR_MODELS')

    def test_source_failure_between_rf_stamps_discards_pending_and_inflight_results(self):
        node = self.node()
        states = self.states()
        node._model_states(states)
        self.assertTrue(node.latest.has_value())
        # Exactly the same sim stamp: fixed-source validation must still run.
        states.pose[1].position.x += .01
        node._model_states(states)
        self.assertTrue(node.fixed_model_guard.failed)
        self.assertFalse(node.latest.has_value())
        self.assertEqual(node.last_metrics['last_status'], 'FIXED_SOURCE_CONTRACT_FAILED')
        self.assertEqual(node.counters['snapshots_dropped'], 1)
        # The actual handler must drop any in-flight response before publication.
        node._handle_worker_response({'type': 'result'})
        self.assertEqual(node.counters['results_rejected'], 1)
        node.link_publisher.publish.assert_not_called()
        self.stamp_ns += 1000000000
        node._model_states(self.states())
        self.assertFalse(node.latest.has_value())
        self.assertEqual(node.counters['snapshots_created'], 1)


if __name__ == '__main__':
    unittest.main()
