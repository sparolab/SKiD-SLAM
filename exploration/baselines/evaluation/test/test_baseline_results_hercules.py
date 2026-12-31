"""baseline_results.py on made-up runs of the town and the city (the made run of exploration/evaluation/test/test_hercules_lines.py).

    python3 -m pytest -p no:cacheprovider exploration/baselines/evaluation/test"""
import json
import os
import subprocess
import sys

import pytest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
EVALUATION = os.environ.get('SKID_EVALUATION_DIR') or os.path.join(HERE, '..', '..', '..', 'evaluation')
sys.path[:0] = [os.path.join(HERE, '..'), os.path.join(EVALUATION, 'test')]
import baseline_results as B  # noqa: E402

E = B.evaluation(EVALUATION, 'hercules')
from test_hercules_lines import Hercules  # noqa: E402

MGG = 'SKID_R1_PLANNER=mgg\nSKID_R2_PLANNER=mgg\nSKID_R3_PLANNER=gbplanner\nSKID_MGG_FRAMES=merge\nSKID_MGG_ROBOTS=robot1,robot2\n'


def said(made, **options):
    run = made.run()
    A = B.collect(E, run, dict(dict(length_s=1000., mesh=None, map=None, fence=None), **options))
    out = []
    B.say(E, run, A, out.append)
    return A, '\n'.join(out)


def mgg(folder, **k):
    made = Hercules(folder, **k)
    made.add('scene_profile_env.txt', MGG)
    return made


@pytest.mark.parametrize('scene', ['town', 'city'])
def test_a_baseline_run_is_read(tmp_path, scene):
    A, text = said(mgg(tmp_path, scene=scene))
    assert A['method'] == 'mgg' and A['scene'] == scene and A['as_long_as_needed']
    assert [x['answer'] for x in A['rows']['contacts']] == ['yes'] * 3
    assert 'contacts (the scene\'s boxes against the body)' in text and 'NOT USABLE' not in text
    assert 'largest 0.010 s' in text and 'readers of the ground truth' in text and 'lost simulator samples' in text
    assert ('no border in this scene' in text) == (scene == 'town')
    assert all(abs(A['distance_m'][r] - .5 * (A['length_s'] - B.DROP_S)) < 8 for r in A['distance_m'])


def test_a_late_stack_makes_the_run_not_usable(tmp_path):
    made = mgg(tmp_path)
    made.delay(.6)
    assert 'NOT USABLE, largest ' in said(made)[1]


def test_a_contact_with_a_box_is_a_result(tmp_path):
    made = mgg(tmp_path)
    x, y = made.truth[3000, 1:3]
    made.boxes = made.boxes + [dict(name='wall', kind='wall', center=[float(x), float(y), 1.], size=[1., 1., 2.], yaw_deg=0.)]
    A, text = said(made)
    assert A['rows']['contacts'][0]['answer'] == 'no' and 'wall at' in text


def test_the_program_reads_the_simulator_from_the_run(tmp_path):
    mgg(tmp_path).run()
    out = subprocess.run([sys.executable, os.path.join(HERE, '..', 'baseline_results.py'), str(tmp_path), '--evaluation', EVALUATION, '--json', str(tmp_path / 'a.json')],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True)
    assert out.returncode == 0 and 'baseline MGGPlanner' in out.stdout, out.stdout
    assert json.load(open(str(tmp_path / 'a.json')))['valid']['simulator'][0]['line'] == 8
