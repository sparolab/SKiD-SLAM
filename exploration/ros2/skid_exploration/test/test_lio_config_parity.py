"""The ROS 2 FAST-LIO parameter files against the ROS 1 ones: the same keys and values, except the listed differences."""
import os

import pytest
import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
ROS2 = os.path.join(HERE, '..', 'config', 'lio')
ROS1 = os.path.join(HERE, '..', '..', '..', 'envs', 'common', 'ros1', 'skid_exploration', 'config', 'lio')
DOUBLES = {'common.time_offset_lidar_to_imu', 'preprocess.blind', 'mapping.acc_cov', 'mapping.gyr_cov',
           'mapping.b_acc_cov', 'mapping.b_gyr_cov', 'mapping.fov_degree', 'mapping.det_range', 'filter_size_surf',
           'filter_size_map', 'cube_side_length'}   # declared as double / float by the node


def flat(d, prefix=''):
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(flat(v, prefix + k + '.'))
        else:
            out[prefix + k] = v
    return out


def test_every_sensor_config_is_ported():
    assert sorted(os.listdir(ROS2)) == sorted(f for f in os.listdir(ROS1) if f.startswith('fastlio_'))


@pytest.mark.parametrize('sensor', ['avia', 'mid360', 'os1'])
def test_same_values(sensor):
    with open(os.path.join(ROS1, 'fastlio_%s.yaml' % sensor)) as f:
        one = flat(yaml.safe_load(f))
    with open(os.path.join(ROS2, 'fastlio_%s.yaml' % sensor)) as f:
        two = flat(yaml.safe_load(f)['/**']['ros__parameters'])
    assert (one.pop('preprocess.lidar_type'), two.pop('preprocess.lidar_type')) == (4, 104)
    assert (two.pop('common.lid_queue_size'), two.pop('common.imu_queue_size')) == (200, 2000)
    assert two == one
    for k in DOUBLES:
        assert isinstance(two[k], float), k
    assert all(isinstance(v, float) for k in ('mapping.extrinsic_T', 'mapping.extrinsic_R') for v in two[k])
