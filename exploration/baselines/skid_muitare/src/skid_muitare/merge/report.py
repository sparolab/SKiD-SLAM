"""What the merge stage did in one run, from its log (muitare_merge.jsonl): how many sequences the selection gave and
how long they were, what their scans cost, how the registrations ended, and for every ActiveMerge which robot it
drove, for how long, and how it ended. Counts only: nothing here judges a run."""
import collections
import json


ENDS = {'merged': 'merged', 'verification_gain_below_threshold': 'budget of Eq. 3',
        'back_to_overlap_timeout': 'no way back in time', 'no_key_pose_outside_overlap': 'no frame viewpoint left'}


def read(path):
    rows = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line:
                try:
                    rows.append(json.loads(line))
                except ValueError:
                    pass                      # a line cut by the end of the run
    return rows


def summary(rows):
    out = {'selections': 0, 'sequences': 0, 'sequences_not_valid': collections.Counter(), 'lengths': collections.Counter(),
           'registrations': collections.Counter(), 'active_merges': [], 'merges': [], 'counts': {}}
    open_merges = {}
    first = min((r['t'] for r in rows if 't' in r), default=0.0)
    for r in rows:
        event, pair, t = r.get('event'), tuple(r.get('pair', ())), r.get('t', first) - first
        if event == 'selection':
            out['selections'] += 1
            if r.get('length'):
                out['sequences'] += 1
                out['lengths'][int(r['length'])] += 1
                if not r.get('valid', True):
                    out['sequences_not_valid'][r.get('reason') or 'not valid'] += 1
        elif event == 'registration':
            out['registrations'][('accepted' if r.get('accepted') else 'refused') + ': ' + str(r.get('reason'))] += 1
        elif event == 'active_merge_assigned':
            open_merges[pair] = {'pair': list(pair), 'agent': r.get('agent'), 'start_s': t, 'w_start': r.get('w'),
                                 'length_start': r.get('length'), 'extending_from_s': None}
        elif event == 'state' and r.get('state') == 'ACTIVE_MERGE' and pair in open_merges:
            if open_merges[pair]['extending_from_s'] is None:
                open_merges[pair]['extending_from_s'] = t
        elif event == 'active_merge_finished' and pair in open_merges:
            m = open_merges.pop(pair)
            m.update(end_s=t, seconds=t - m['start_s'], end=ENDS.get(r.get('reason'), str(r.get('reason'))))
            out['active_merges'].append(m)
        elif event == 'submap_merge' and 'w' in r:
            out['merges'].append({'pair': list(pair), 'at_s': t, 'w': r['w'], 'length': r.get('length')})
        elif event == 'counts':
            out['counts'] = {k: v for k, v in r.items() if k not in ('event', 't')}
    for m in open_merges.values():
        m.update(end_s=None, seconds=None, end='still on at the end of the log')
        out['active_merges'].append(m)
    return out


def text(s):
    lines = ['selections: %d, with a sequence: %d' % (s['selections'], s['sequences'])]
    if s['lengths']:
        lines.append('sequence lengths (keyframes: how often): ' + ', '.join('%d: %d' % kv for kv in sorted(s['lengths'].items())))
    for reason, n in sorted(s['sequences_not_valid'].items()):
        lines.append('  not valid, %s: %d' % (reason, n))
    for what, n in sorted(s['registrations'].items()):
        lines.append('registration %s: %d' % (what, n))
    c = s['counts']
    if c:
        lines.append('scans asked / here / missing: %s / %s / %s; bytes of scans over the link: %s' % (
            c.get('scans_asked'), c.get('scans_here'), c.get('scans_missing'), c.get('link_scan_bytes')))
        lines.append('selection time: %s s in all, longest %s s; registration calls %s, program failures %s' % (
            c.get('select_s'), c.get('select_max_s'), c.get('register_calls'), c.get('register_failures')))
    lines.append('ActiveMerge: %d' % len(s['active_merges']))
    for m in s['active_merges']:
        lines.append('  %s drives %s from %.0f s, %s: %s (w %.3f, %s keyframes at its start)' % (
            ' - '.join(m['pair']), m['agent'], m['start_s'],
            'for %.0f s' % m['seconds'] if m['seconds'] is not None else 'not ended', m['end'], m['w_start'] or 0.0,
            m['length_start']))
    for m in s['merges']:
        lines.append('merge %s at %.0f s: w %.3f, %s keyframes' % (' - '.join(m['pair']), m['at_s'], m['w'], m['length']))
    if not s['merges']:
        lines.append('no merge')
    return '\n'.join(lines)
