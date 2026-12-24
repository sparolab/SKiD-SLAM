"""The ROS 2 messages are the ROS 1 messages: same names, same fields in the same order, same types.

ROS 1 `time` is builtin_interfaces/Time here (ROS 2 has no builtin time); every other type is unchanged. Checked on
the generated Python classes, so the build's own rosidl output is what is compared, not the .msg text. Same check as
skid_msgs/test/test_msg_parity.py.
"""
import glob
import importlib
import os
import re

ROS1_DIR = os.environ.get('SKID_AERIAL_NAVIGATION_ROS1_DIR',
                          os.path.join(os.path.dirname(__file__), '..', '..', '..', 'envs', 'common', 'ros1', 'aerial',
                                       'skid_aerial_navigation', 'msg'))
PRIMITIVES = {'bool': 'boolean', 'byte': 'octet', 'char': 'uint8', 'float32': 'float', 'float64': 'double'}


def ros1_fields(path):
    fields = []
    for line in open(path):
        line = line.split('#', 1)[0].strip()
        if not line or '=' in line:  # blank, comment, constant (none today)
            continue
        typ, name = line.split()[:2]
        fields.append((name, typ))
    return fields


def ros2_type_string(typ):
    m = re.fullmatch(r'([\w/]+)(\[\])?', typ)
    base, seq = m.group(1), bool(m.group(2))
    if base == 'time':
        base = 'builtin_interfaces/Time'
    if base == 'Header':
        base = 'std_msgs/Header'
    if '/' in base:
        pkg, name = base.split('/')
        s = '%s/%s' % (pkg, name)
    elif base[0].isupper():  # same package
        s = 'skid_aerial_navigation/%s' % base
    else:
        s = PRIMITIVES.get(base, base)
    return 'sequence<%s>' % s if seq else s


def test_every_ros1_message_has_a_twin():
    names = sorted(os.path.basename(p)[:-4] for p in glob.glob(os.path.join(ROS1_DIR, '*.msg')))
    assert names == ['AerialStatus', 'PlanningScanOrigin'], names
    mod = importlib.import_module('skid_aerial_navigation.msg')
    for n in names:
        assert hasattr(mod, n), n


def test_fields_match():
    mod = importlib.import_module('skid_aerial_navigation.msg')
    for path in sorted(glob.glob(os.path.join(ROS1_DIR, '*.msg'))):
        name = os.path.basename(path)[:-4]
        cls = getattr(mod, name)
        got = list(cls.get_fields_and_field_types().items())
        want = [(f, ros2_type_string(t)) for f, t in ros1_fields(path)]
        assert got == want, (name, got, want)
