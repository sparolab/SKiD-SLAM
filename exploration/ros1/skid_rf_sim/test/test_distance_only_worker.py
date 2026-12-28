"""Exercise the real worker protocol with no Sionna/site packages or RF mesh."""
import copy
import json
import math
from pathlib import Path
import select
import subprocess
import sys
import time
import unittest

WORKER = Path(__file__).resolve().parents[1] / 'scripts/sionna_rt_worker.py'


class DistanceOnlyWorkerTests(unittest.TestCase):
    def setUp(self):
        self.radios = [dict(id=name, position=position, orientation=[0., 0., 0.],
                            tx_power_dbm=power)
                       for name, position, power in (
                           ('anchor_1', [0., 0., 2.], 12.),
                           ('robot1', [3., 4., 2.], 12.),
                           ('robot2', [6., 8., 2.], 17.),
                           ('robot3', [0., 0., 7.], 12.))]
        self.init = dict(type='init', protocol_version=1,
                         propagation_model='distance_only', backend='distance_only',
                         scene_id='synthetic_distance_test', config_id='distance_test_v1',
                         scene_path='/does/not/exist/wall_geometry.xml',
                         frequency_hz=2412000000., distance_min_m=1.,
                         max_snapshot_age_s=2.,
                         radio_ids=[r['id'] for r in self.radios],
                         radio_source_types={r['id']: 'fixed_anchor' if i == 0 else 'moving_peer'
                                             for i, r in enumerate(self.radios)},
                         fixed_radios={'anchor_1': {k: v for k, v in self.radios[0].items()
                                                   if k != 'id'}})
        self.process = None

    def tearDown(self):
        if self.process:
            if self.process.poll() is None:
                self.process.stdin.write('{"type":"shutdown"}\n')
                self.process.stdin.flush()
            try:
                self.process.wait(timeout=3.)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=3.)
            for stream in (self.process.stdin, self.process.stdout, self.process.stderr):
                stream.close()

    def exchange(self, request):
        self.process.stdin.write(json.dumps(request) + '\n')
        self.process.stdin.flush()
        ready, _, _ = select.select([self.process.stdout], [], [], 5.)
        self.assertTrue(ready, 'worker response timed out')
        response = self.process.stdout.readline()
        self.assertTrue(response, 'worker exited before response')
        return json.loads(response)

    def start(self):
        # -S forbids the Sionna/NumPy/site environment even if locally installed.
        self.process = subprocess.Popen([sys.executable, '-S', str(WORKER)],
                                        stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        stderr=subprocess.PIPE, text=True)
        return self.exchange(self.init)

    def snapshot(self, radios=None, age_s=0.):
        return self.exchange(dict(type='snapshot', protocol_version=1, run_id=7,
                                  snapshot_id=19, source_stamp_sec=2.4,
                                  capture_wall_monotonic_ns=time.monotonic_ns() - int(age_s * 1e9),
                                  radios=self.radios if radios is None else radios))

    @staticmethod
    def link(result, tx='anchor_1', rx='robot1'):
        return next(row for row in result['links'] if row['tx_id'] == tx and row['rx_id'] == rx)

    def test_no_mesh_or_sionna_dependencies_and_truthful_metadata(self):
        ready = self.start()
        self.assertEqual(ready['type'], 'ready')
        self.assertEqual(ready['backend'], 'distance_only')
        self.assertEqual(ready['scene_transmitter_names'], [])
        for field in ('sionna_version', 'mitsuba_version', 'drjit_version'):
            self.assertEqual(ready[field], '')
        result = self.snapshot()
        self.assertEqual((result['run_id'], result['snapshot_id'], result['source_stamp_sec']),
                         (7, 19, 2.4))
        self.assertEqual(len(result['links']), 12)
        self.assertTrue(all(r['status'] == 'VALID' and r['path_count'] == 1
                            for r in result['links']))
        self.assertTrue(all(r['tx_source_type'] == self.init['radio_source_types'][r['tx_id']]
                            for r in result['links']))
        # Published link data still has no position, bearing or range fields.
        self.assertEqual(set(result['links'][0]), {
            'tx_id', 'rx_id', 'tx_source_type', 'path_count', 'path_gain_linear',
            'path_gain_db', 'simulated_rx_power_dbm', 'status', 'detail'})

    def test_inverse_square_altitude_and_directional_tx_power(self):
        self.start()
        result = self.snapshot()
        near = self.link(result)
        far = self.link(result, rx='robot2')
        vertical = self.link(result, rx='robot3')
        expected_power = 12. + 10. * math.log10((299792458. / (4. * math.pi * 2412000000. * 5.)) ** 2)
        self.assertAlmostEqual(near['simulated_rx_power_dbm'], expected_power, places=10)
        self.assertAlmostEqual(near['path_gain_linear'] / far['path_gain_linear'], 4.)
        self.assertAlmostEqual(near['simulated_rx_power_dbm'] - far['simulated_rx_power_dbm'],
                               6.020599913279624, places=10)
        self.assertEqual(near['simulated_rx_power_dbm'], vertical['simulated_rx_power_dbm'])
        reverse = self.link(result, tx='robot2', rx='anchor_1')
        self.assertAlmostEqual(reverse['simulated_rx_power_dbm'] - far['simulated_rx_power_dbm'], 5.)

    def test_orientation_material_and_solver_settings_have_no_effect(self):
        # Even LOS disabled and arbitrary wall/material settings cannot occlude
        # an analytic distance-only link; no scene file is read.
        self.init.update(antenna_pattern='unused', polarization='unused',
                         material_profile='unused', solver={'los': False, 'refraction': False})
        self.start()
        before = self.snapshot()
        turned = copy.deepcopy(self.radios)
        turned[1]['orientation'] = [1.2, .7, -.8]
        turned[1]['position'] = [-3., -4., 2.]
        after = self.snapshot(turned)
        self.assertEqual(self.link(before)['simulated_rx_power_dbm'],
                         self.link(after)['simulated_rx_power_dbm'])

    def test_zero_and_submetre_distance_are_bounded(self):
        self.start()
        for position in ([0., 0., 2.], [0., .2, 2.], [0., 1., 2.]):
            self.radios[1]['position'] = position
            result = self.link(self.snapshot())
            self.assertAlmostEqual(result['simulated_rx_power_dbm'], -28.095329291245648, places=6)
            self.assertTrue(math.isfinite(result['path_gain_linear']))

    def test_stale_input_has_no_valid_power(self):
        self.start()
        result = self.snapshot(age_s=3.)
        self.assertTrue(all(r['status'] == 'STALE_INPUT' and r['simulated_rx_power_dbm'] is None
                            for r in result['links']))

    def test_fixed_installation_change_and_nonfinite_position_are_rejected(self):
        self.start()
        invalid = copy.deepcopy(self.radios)
        invalid[0]['position'][0] = 1.
        self.assertEqual(self.snapshot(invalid)['type'], 'snapshot_error')
        invalid = copy.deepcopy(self.radios)
        invalid[1]['position'][0] = float('nan')
        self.assertEqual(self.snapshot(invalid)['type'], 'snapshot_error')
        self.assertEqual(self.snapshot()['type'], 'result')

    def test_invalid_minimum_distance_is_rejected(self):
        self.init['distance_min_m'] = 0.
        self.assertEqual(self.start()['type'], 'init_error')

    def test_unknown_model_fails_instead_of_falling_back_to_rt(self):
        self.init['propagation_model'] = 'distance_typo'
        self.assertEqual(self.start()['type'], 'init_error')

    def test_missing_or_removed_model_is_refused(self):
        # A request without a model used to mean ray tracing; that model is gone, so nothing is assumed.
        for model in (None, 'sionna_rt'):
            self.tearDown()
            self.init.pop('propagation_model', None)
            if model:
                self.init['propagation_model'] = model
            self.assertEqual(self.start()['type'], 'init_error')


if __name__ == '__main__':
    unittest.main()
