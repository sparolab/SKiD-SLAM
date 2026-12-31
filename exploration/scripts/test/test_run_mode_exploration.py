#!/usr/bin/env python3
"""run.launch exploration:=<method> (ros1/scripts/run_mode.py method_profile): the option selects a run profile by name
and nothing else. No ROS, no simulator: python3 exploration/scripts/test/test_run_mode_exploration.py"""
import importlib.util
import os
import re
import sys
import tempfile
import unittest

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
spec = importlib.util.spec_from_file_location('run_mode', os.path.join(REPO, 'ros1', 'scripts', 'run_mode.py'))
run_mode = importlib.util.module_from_spec(spec)
spec.loader.exec_module(run_mode)
run_mode.last_word = lambda line: None      # no word after roslaunch here
CONFIGS = os.path.join(REPO, 'exploration', 'configs')
PROFILE = {'mtare': 'campus_mtare', 'mui_tare': 'campus_muitare', 'mgg': 'campus_mgg',
           'heha': 'campus_heha'}


ROOT = os.path.join(REPO, 'exploration')
OVERLAY = {'mtare': 'mtare', 'mui_tare': 'muitare', 'mgg': 'mgg', 'heha': 'heha'}


def refused(*args, **kwargs):
    """The message of a refused selection (exit 2), or None."""
    words = []
    run_mode.print, old = (lambda *a, **k: words.append(' '.join(str(x) for x in a))), getattr(run_mode, 'print', None)
    try:
        run_mode.method_profile(*args, **kwargs)
    except SystemExit as e:
        return '%s | %s' % (e.code, ' '.join(words))
    finally:
        if old is None:
            del run_mode.print
        else:
            run_mode.print = old
    return None


def selected(config, method, **kwargs):
    return run_mode.method_profile(config, method, ROOT, **kwargs)


class MethodProfile(unittest.TestCase):
    def test_nothing_given_is_the_config_itself(self):
        for config in ('campus', 'mine', 'campus_mtare', 'campus_mine', 'no_such_profile'):
            self.assertEqual(selected(config, ''), (config, '', ''))     # not even looked at

    def test_skidpp_is_the_scenes_own_profile(self):
        for config in ('campus', 'mine', 'indoor', 'tunnel', 'town', 'city'):
            self.assertEqual(selected(config, 'skidpp'), (config, '', ''))

    def test_a_baseline_on_campus_is_its_existing_profile_and_no_overlay(self):
        self.assertEqual(sorted(PROFILE), sorted(m for m in run_mode.METHODS if m != 'skidpp'))
        for method, profile in PROFILE.items():
            self.assertTrue(os.path.isfile(os.path.join(CONFIGS, profile + '.env')), profile)
            for config in ('campus', profile):     # the scene and the method, or the profile named as well
                got = selected(config, method)
                self.assertEqual(got[:2], (profile, ''), (config, method))
                if method == 'mgg':
                    self.assertIn('has run on an earlier version of the environment, not yet on this one', got[2])
                else:
                    self.assertEqual(got[2], '', (config, method))

    def test_a_baseline_in_another_gazebo_scene_is_the_scene_under_the_overlay(self):
        for method in ('mgg', 'mui_tare', 'mtare', 'heha'):
            for scene in ('mine', 'indoor', 'tunnel', 'town', 'city'):
                profile, overlay, warning = selected(scene, method)
                self.assertEqual((profile, overlay), (scene, OVERLAY[method]), (scene, method))
                self.assertTrue(os.path.isfile(os.path.join(ROOT, 'baselines', 'methods', overlay + '.env')))
                if scene in ('mine', 'town', 'city'):
                    self.assertEqual(warning, '')
                else:
                    self.assertIn('has not yet been run in config:=%s' % scene, warning)

    def test_refused_pairs_say_why(self):
        """No pair is refused now; a line of the status file still refuses one, with its reason."""
        with tempfile.TemporaryDirectory() as root:
            os.makedirs(os.path.join(root, 'baselines', 'methods')); os.makedirs(os.path.join(root, 'configs'))
            for name in ('configs/mine.env', 'baselines/methods/mgg.env'):
                open(os.path.join(root, name), 'w').close()
            with open(os.path.join(root, 'baselines', 'scenes.txt'), 'w') as f:
                f.write('mgg mine refused no floor for it\n')
            self.assertIn('no floor for it', refused('mine', 'mgg', root) or '')

    def test_the_status_file(self):
        """Every line names a method and a scene of the argument, with a known status and a reason; a pair once."""
        seen = set()
        with open(os.path.join(ROOT, 'baselines', 'scenes.txt')) as f:
            for line in f:
                if line.startswith('#') or not line.strip():
                    continue
                method, scene, status, reason = line.split(None, 3)
                self.assertIn(method, OVERLAY, line)
                self.assertIn(scene, run_mode.SCENES, line)
                self.assertIn(status, ('run', 'earlier', 'refused'), line)
                self.assertTrue(reason.strip(), line)
                self.assertNotIn((method, scene), seen, line)
                seen.add((method, scene))
                self.assertEqual(run_mode.pair_status(ROOT, method, scene), (status, reason.strip()))
        self.assertEqual(run_mode.pair_status(ROOT, 'mgg', 'indoor'), ('', ''))
        # a pair is called run only after a start of it has passed on this version: add it here with that run
        self.assertEqual(sorted(p for p in seen if run_mode.pair_status(ROOT, *p)[0] == 'run'),
                         sorted([(m, 'campus') for m in ('heha', 'mtare', 'mui_tare')] + [(m, s) for m in OVERLAY for s in ('mine', 'town', 'city')]))

    def test_a_run_pair_has_no_warning(self):
        with tempfile.TemporaryDirectory() as root:
            os.makedirs(os.path.join(root, 'baselines', 'methods')); os.makedirs(os.path.join(root, 'configs'))
            for name in ('mine.env', 'campus.env', 'campus_mgg.env'):
                open(os.path.join(root, 'configs', name), 'w').close()
            open(os.path.join(root, 'baselines', 'methods', 'mgg.env'), 'w').close()
            with open(os.path.join(root, 'baselines', 'scenes.txt'), 'w') as f:
                f.write('# a comment\nmgg mine run anchor_run_x\nmgg campus run anchor_run_y\n')
            self.assertEqual(run_mode.method_profile('mine', 'mgg', root), ('mine', 'mgg', ''))
            self.assertEqual(run_mode.method_profile('campus', 'mgg', root), ('campus_mgg', '', ''))

    def test_an_unknown_method_is_refused_with_the_list(self):
        said = refused('campus', 'mtare2', ROOT)
        self.assertTrue(said.startswith('2 |'), said)
        for method in run_mode.METHODS:
            self.assertIn(method, said)

    def test_a_profile_that_is_not_a_scene_is_refused(self):
        for config in ('campus_basic', 'campus_mine', 'flow', 'no_such_scene'):
            said = refused(config, 'mgg', ROOT)
            self.assertIsNotNone(said, config)
            self.assertIn('needs a scene', said)
            self.assertIn('campus, mine, indoor, tunnel, town, city', said)

    def test_a_profile_of_another_method_is_refused(self):
        self.assertIn('config:=campus_mtare is the profile of exploration:=mtare', refused('campus_mtare', 'heha', ROOT))
        self.assertIn('not of exploration:=skidpp', refused('campus_heha', 'skidpp', ROOT))

    def test_tare_alone_is_not_a_method(self):
        self.assertIsNotNone(refused('campus', 'tare', ROOT))

    def test_a_method_that_is_not_built_names_the_setup(self):
        for scene in ('campus', 'indoor'):
            said = refused(scene, 'mui_tare', ROOT, built=lambda package: package == 'skid_tare')
            self.assertIn('skid_muitare is not there', said)
            self.assertIn('bash exploration/baselines/setup_baselines.sh muitare', said)
        self.assertEqual(selected('campus', 'mui_tare', built=lambda package: True)[:2], ('campus_muitare', ''))
        self.assertEqual(selected('campus', 'skidpp', built=lambda package: False), ('campus', '', ''))

    def test_built_is_read_from_the_runs_workspace(self):
        with tempfile.TemporaryDirectory() as ws:
            os.makedirs(os.path.join(ws, 'devel', 'share', 'skid_mgg'))
            old = os.environ.get('SKID_WS'); os.environ['SKID_WS'] = ws
            try:
                self.assertTrue(run_mode.package_built('skid_mgg'))
            finally:
                if old is None:
                    del os.environ['SKID_WS']
                else:
                    os.environ['SKID_WS'] = old


class Started(Exception):
    pass


def started(config, method):
    """What exploration() would start for config:= and exploration:=: the command and its environment. Nothing is started:
    the master, the guard and the child are stand-ins."""
    import argparse
    seen = {}

    def popen(command, env=None, **kwargs):
        seen['command'], seen['env'] = list(command), dict(env)
        raise Started()
    keep = (run_mode.master_port, run_mode.subprocess.call, run_mode.subprocess.Popen, run_mode.package_built, run_mode.note)
    run_mode.master_port, run_mode.subprocess.call = (lambda: 11311), (lambda *a, **k: 0)
    run_mode.subprocess.Popen, run_mode.package_built, run_mode.note = popen, (lambda package: True), (lambda *a, **k: None)
    try:
        run_mode.exploration(argparse.Namespace(config=config, exploration=method, stop='', seed='', output='', rviz='false',
                                                rerun='', exploration_dir=os.path.join(REPO, 'exploration'), node_name=''))
    except Started:
        pass
    finally:
        (run_mode.master_port, run_mode.subprocess.call, run_mode.subprocess.Popen, run_mode.package_built, run_mode.note) = keep
    return seen


class SameRun(unittest.TestCase):
    def test_the_option_starts_what_the_profile_alone_starts(self):
        for method, profile in PROFILE.items():
            with_option, alone = started('campus', method), started(profile, '')
            self.assertTrue(alone['command'], profile)
            self.assertEqual(with_option['command'], alone['command'], method)
            self.assertEqual(with_option['env'], alone['env'], method)
            self.assertIn(profile, alone['command'])

    def test_skidpp_and_nothing_start_the_scene(self):
        self.assertEqual(started('campus', 'skidpp'), started('campus', ''))

    def test_another_scene_starts_its_own_profile_with_the_overlay_named(self):
        """mine with a method: the scene's profile as for our own run, and after it the overlay's name; the rest equal."""
        for method in ('mgg', 'mui_tare'):
            for scene in ('mine', 'indoor', 'tunnel'):
                ours, with_method = started(scene, ''), started(scene, method)
                self.assertEqual(with_method['env'], ours['env'], (scene, method))
                self.assertEqual(ours['command'][-4:], [scene, ours['command'][-3], ours['command'][-2], scene])
                self.assertEqual(with_method['command'][:2], ours['command'][:2])
                self.assertEqual(with_method['command'][2:], [scene + '_' + OVERLAY[method], ours['command'][-3], ours['command'][-2], scene, OVERLAY[method]])


class Hercules(unittest.TestCase):
    def test_the_overlay_reaches_the_run_and_only_with_a_method(self):
        keep = run_mode.hercules_simulator_answers, os.environ.get('HERCULES_METHOD')
        run_mode.hercules_simulator_answers = lambda port: True
        os.environ['HERCULES_METHOD'] = 'left_over'
        try:
            for scene in ('town', 'city'):
                ours = started(scene, '')
                self.assertNotIn('HERCULES_METHOD', ours['env'], scene)
                for method, overlay in OVERLAY.items():
                    run = started(scene, method)
                    self.assertEqual(run['command'], ours['command'], (scene, method))
                    self.assertEqual(run['env'], dict(ours['env'], HERCULES_METHOD=overlay), (scene, method))
        finally:
            run_mode.hercules_simulator_answers = keep[0]
            if keep[1] is None:
                del os.environ['HERCULES_METHOD']
            else:
                os.environ['HERCULES_METHOD'] = keep[1]


class Launch(unittest.TestCase):
    def test_the_argument_is_empty_by_default_and_reaches_the_script(self):
        with open(os.path.join(REPO, 'ros1', 'launch', 'run.launch')) as f:
            text = f.read()
        self.assertRegex(text, r'<arg name="exploration" default=""')
        self.assertIn('--exploration=$(arg exploration)', text)
        self.assertEqual(len(re.findall(r'--exploration=', text)), 1)

    def test_the_launch_file_is_well_formed(self):
        import xml.dom.minidom
        document = xml.dom.minidom.parse(os.path.join(REPO, 'ros1', 'launch', 'run.launch'))
        named = [a for a in document.getElementsByTagName('arg') if a.getAttribute('name') == 'exploration']
        self.assertEqual(len(named), 1)
        self.assertEqual(named[0].getAttribute('default'), '')


if __name__ == '__main__':
    unittest.main()
