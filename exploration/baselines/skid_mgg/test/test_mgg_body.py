#!/usr/bin/env python3
"""footprint_body_length and _width (config/<platform>.yaml) are the body of the platform's navigation settings."""
import os

import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
NAVIGATION = os.path.join(HERE, '../../../ros1/skid_hardware/config/navigation')


def body(platform):
    with open(os.path.join(HERE, '../config', platform + '.yaml')) as f:
        lines = [l for l in f if l.strip().startswith('footprint_body_')]   # the file has roslaunch's rad(...)
    return {k.strip(): float(v) for k, v in (l.split('#')[0].split(':') for l in lines)}


def test_body_is_the_vehicle_of_the_navigation():
    for platform in ('scout', 'anymal_c', 'hercules_husky', 'hercules_go2'):
        with open(os.path.join(NAVIGATION, platform + '.yaml')) as f:
            vehicle = yaml.safe_load(f)['localPlanner']
        assert body(platform) == {'footprint_body_length': vehicle['vehicleLength'], 'footprint_body_width': vehicle['vehicleWidth']}


def test_town_and_city_have_the_values_of_our_planners_files():
    """The Husky's and the Go2's file: sensor, robot box, speed and LiDAR height as in the files our own planners read."""
    def value(path, key, block=None):
        """The value of a key; block: the sensor it belongs to."""
        with open(path) as f:
            lines = [l.split('#')[0].rstrip() for l in f]
        if block:
            lines = lines[lines.index('  %s:' % block) + 1:]
        return next(l.split(':', 1)[1].strip() for l in lines if l.strip().startswith(key + ':'))
    gb = os.path.join(HERE, '../../../ros1/skid_hardware/config/gbplanner')
    for platform, ours, height in (('hercules_husky', 'cute', '0.574'), ('hercules_go2', 'gbplanner3', '0.467')):
        mgg, own = os.path.join(HERE, '../config', platform + '.yaml'), os.path.join(gb, platform, ours, 'gbplanner_config.yaml')
        for key, block in (('size', None), ('sensor_list', None), ('v_max', None), ('v_homing_max', None), ('max_range', 'OS1'), ('fov', 'OS1'),
                           ('resolution', 'OS1'), ('frontier_percentage_threshold', 'OS1')):
            a, b = value(mgg, key, block), value(own, key, block)
            assert a == b or a.replace('.0', '') == b.replace('.0', ''), (platform, key, a, b)
        assert value(mgg, 'robot_height') == height
        for name in ('voxblox_config.yaml', 'planner_control_interface_config.yaml', 'skid_bridge.yaml'):   # mgg.launch reads them there
            assert os.path.isfile(os.path.join(gb, platform, ours, name)), (platform, name)
