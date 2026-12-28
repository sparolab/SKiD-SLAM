"""The logging that is off by default: art_failure_view.py's reader of ART's graph file, and process_memory.py."""
import importlib.util
import os
import struct
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def load(path):
    spec = importlib.util.spec_from_file_location(os.path.basename(path)[:-3], os.path.join(HERE, path))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


view, memory = load('../../scripts/art/art_failure_view.py'), load('../../../../scripts/run/scene_runs/process_memory.py')


def test_graph_file(tmp_path):
    b = b'ARTGRAPH1' + struct.pack('<4i', 3, 1, 1, 1)
    for i in range(3):
        b += struct.pack('<7fiB', i, 0, 0, 0, 0, 0, 1, i, 1)
    b += struct.pack('<iiB', 0, 1, 1) + struct.pack('<2i', 0, 2)
    (tmp_path / 'g.bin').write_bytes(b)
    v, e, s, g = view.read_graph(str(tmp_path / 'g.bin'))
    assert v['pose'][:, 0].tolist() == [0, 1, 2] and (e['a'][0], e['b'][0]) == (0, 1) and s.tolist() == [0] and g.tolist() == [2]
    c = view.components(3, [(0, 1)])
    assert c[0] == c[1] != c[2]


def test_picture():
    z = np.zeros((40, 40)); z[22, 20] = 1.0; z[20, 23] = np.nan
    p = view.picture(z, .2, 0., 0., (4., 4., 0.), half=1.0)
    assert p[5][5] == 'S' and p[5][7] == '#' and p[2][5] == ' '


def test_a_process_of_the_run_is_found(tmp_path):
    d = tmp_path / '42'; d.mkdir()
    (d / 'environ').write_bytes(b'A=1\0SKID_SCENE_RUN_ID=/r\0ROS_NAMESPACE=/robot2\0'); (d / 'cmdline').write_bytes(b'/x/python3\0/s/art_nav_adapter.py\0__name:=art_nav_adapter\0')
    (d / 'status').write_text('Name:\tp\nRssAnon:\t 2048 kB\nRssFile:\t 1024 kB\nRssShmem:\t 0 kB\nVmSwap:\t 0 kB\n')
    r = list(memory.of_run('/r', str(tmp_path)))
    assert len(r) == 1 and r[0]['name'] == 'robot2/art_nav_adapter' and r[0]['anon_mb'] == 2.0 and r[0]['file_mb'] == 1.0
    assert not list(memory.of_run('/other', str(tmp_path)))


def test_container_of_both_kinds(tmp_path):
    (tmp_path / 'memory.stat').write_text('anon 1048576\nfile 3145728\n')
    assert memory.container(str(tmp_path))['anon_mb'] == 1.0 and memory.container(str(tmp_path))['file_mb'] == 3.0


def test_off_by_default():
    launch = open(os.path.join(HERE, '../../launch/include/art_nav.launch')).read()
    assert launch.count('$(optenv SKID_ART_FAILURE_DUMP_S 0)') == 2
    for f in ('scripts/run_scene.sh', 'envs/hercules/ros1/run_hercules.sh'):
        assert '"${SKID_PROCESS_MEMORY_S:-0}" != 0' in open(os.path.join(HERE, '../../../..', f)).read()
