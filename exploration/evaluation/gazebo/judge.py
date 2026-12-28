"""The 14 lines for the Gazebo scenes: which program answers which, and what is special here."""
import itertools
import os
import re

import yaml

import contacts
import corrected
import frames
import health
import live_parts
import registrations
import standing
import team
from records import Missing, row, tried, whole

ENVS = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'envs')
DROP_S = 5.0      # the robots are dropped onto the ground at the start: their tilt counts from here on
LIMIT_M = 2.0


def anchor(scene):
    path = os.path.join(ENVS, 'common', 'ros1', 'skid_rf_sim', 'config', '%s_fixed_anchor_three.yaml' % scene)
    if not os.path.exists(path):
        raise Missing('the anchor of the scene %s' % scene)
    return yaml.safe_load(open(path))['radios']['anchor_1']['fixed_position'][:2]


def keyframe_links(run, options):
    """Line 1: a keyframe was delivered on every directed link"""
    want = set(itertools.permutations(run.robots, 2))
    got = {tuple(line.split(',')[1:3]) for line in open(run.need('link_log.csv')) if ',keyframe,' in line and line.rstrip().endswith(',1')} & want
    note = ', '.join('%s to %s nothing' % (run.name[a], run.name[b]) for a, b in sorted(want - got))
    return [row(1, 'yes' if got == want else 'no' if whole(run, options) else 'not shown', 'keyframes delivered on %d of %d directed links' % (len(got), len(want)), 'all', note)]


def twice(run, line, rows_between, only_first=False):
    """The first frame held (line 4), or the first and the last (line 9), under 2 m: that decides here. rows_between is looked at beside it."""
    rows, held = [], frames.held(run)
    for (r, q), both in held.items():
        name = '%s in the frame of %s' % (run.name[q], run.name[r])
        if not both:
            rows.append(row(line, 'no', name + ': never in its frame', '%g m' % LIMIT_M))
            continue
        looks = both[:1] if only_first else both
        size = [(xy ** 2 + z ** 2) ** .5 for _, xy, z, _ in looks]
        value = ', '.join('%s %.2f m (%.2f m in xy, %.2f m in height) at %.0f s' % (w, s, x[1], x[2], x[0]) for w, s, x in zip(('first', 'last'), size, looks))
        rows.append(row(line, 'no' if max(size) >= LIMIT_M else 'yes', '%s: %s' % (name, value), '%g m' % LIMIT_M))
    over = [x for x in rows_between if x['answer'] == 'no']
    here = any(x['answer'] == 'no' for x in rows)
    other = 'the frame at the first auction' if only_first else 'every 10 s'
    said = ['the first frame held decides' if only_first else 'looked at twice, not in between']
    if over and not here:
        said.append('THE TWO LOOKS DISAGREE: under 2 m here, but 2 m or more, or no frame, %s' % ('at the first auction' if only_first else 'in between'))
    if here and not over:
        said.append('THE TWO LOOKS DISAGREE: 2 m or more here, but under 2 m in %s' % ('the frame at the first auction' if only_first else 'every look in between'))
    said.append('%s, beside it, not deciding: %s' % (other, '; '.join('%s, %s' % (x['note'], x['value']) for x in over[:3]) if over else 'nothing at 2 m or more'))
    rows[-1]['note'] = '; '.join(said)
    return rows


def first_frame(run, options):
    return twice(run, 4, frames.first_auction_frame(run, options), only_first=True)


def frame_to_the_end(run, options):
    rows = twice(run, 9, frames.common_frame(run, options))
    if not whole(run, options):
        rows.append(row(9, 'not shown', 'the run is too short'))
    return rows


def speed(run, options):
    """Line 8: the simulator waits for the stack here, so a delay is not measured. The real-time factor, from the two times in the log's lines"""
    pairs = [(float(a), float(b)) for a, b in re.findall(r'\[(\d{10}\.\d+), (\d+\.\d+)\]', run.text('launch.log')) if float(b) > run.start]
    if len(pairs) < 2 or max(pairs)[0] <= min(pairs)[0]:
        return [row(8, 'not measured', 'the real-time factor is not known either')]
    a, b = min(pairs), max(pairs)
    return [row(8, 'not measured', 'real-time factor %.3f' % ((b[1] - a[1]) / (b[0] - a[0])))]


def border(run, options):
    path = options.get('fence') or os.path.join(ENVS, 'gazebo', run.scene, 'ros1', 'config', 'scene_fence.yaml')
    if run.scene != 'campus' and not options.get('fence'):
        return [row(14, '', 'this scene has no border')]
    rows = team.inside(run, yaml.safe_load(open(path))['keep_in'])
    return rows if whole(run, options) else [dict(x, answer='no' if x['answer'] == 'no' else 'not shown') for x in rows]


def judge(run, options):
    return (tried(1, keyframe_links, run, options)
            + tried((2, 5, 6), lambda: team.judge(run, options, anchor(run.scene)))
            + tried(3, registrations.judge, run, options)
            + tried(4, first_frame, run, options)
            + tried(7, health.dead, run, options)
            + tried(7, health.falls, run, options, DROP_S)
            + tried(8, speed, run, options)
            + tried(9, frame_to_the_end, run, options)
            + tried(10, contacts.judge, run, options)
            + tried(11, corrected.judge, run, options)
            + tried((12, 13), standing.judge, run, options)
            + tried(14, border, run, options)
            + tried('lost map parts', live_parts.live_parts, run, options))
