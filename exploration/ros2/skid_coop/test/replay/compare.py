#!/usr/bin/env python3
"""Compare two replay outputs (coop_cbba_<robot>.jsonl; plan_ms and the start line's stamp are not compared).

  compare.py <dir a> <dir b> [--skip-start] [--show N]
Prints, per robot, whether the logs are equal line for line and the first N differing lines; with two outputs of
different team_known handling (drive_ros2.py with and without --replace), also the fusion_team_known cell counts and
the first event that differs in kind. Exit code 0 when all robots are equal.
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from replay_core import ROBOTS, compare, load_log  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('a')
    ap.add_argument('b')
    ap.add_argument('--skip-start', action='store_true')
    ap.add_argument('--show', type=int, default=2)
    args = ap.parse_args()
    res = compare(args.a, args.b, skip_start=args.skip_start)
    ok = True
    for r in ROBOTS:
        x = res[r]
        ok &= x['equal']
        print('%s: %d | %d lines, %s' % (r, x['lines_a'], x['lines_b'], 'equal' if x['equal'] else 'DIFFERENT'))
        if x['equal']:
            continue
        a = load_log(os.path.join(args.a, 'coop_cbba_%s.jsonl' % r))
        b = load_log(os.path.join(args.b, 'coop_cbba_%s.jsonl' % r))
        diff = [i for i in range(max(len(a), len(b))) if i >= len(a) or i >= len(b) or a[i] != b[i]]
        print('  %d differing lines; first at line %d' % (len(diff), diff[0]))
        for i in diff[:args.show]:
            for tag, l in (('a', a), ('b', b)):
                print('  %s %s' % (tag, json.dumps(l[i])[:240] if i < len(l) else None))
        ka = [e['event'] for e in a if e['event'] != 'state']
        kb = [e['event'] for e in b if e['event'] != 'state']
        k = next((i for i, (p, q) in enumerate(zip(ka, kb)) if p != q), None)
        if k is not None:
            print('  first event of another kind: #%d a=%s b=%s' % (k, ka[k], kb[k]))
        for tag, l in (('a', a), ('b', b)):
            cells = [(e['data']['mate'], e['data']['cells']) for e in l if e['event'] == 'fusion_team_known']
            if cells:
                print('  %s fusion_team_known (mate, cells): %s%s' % (tag, cells[:8], ' ...' if len(cells) > 8 else ''))
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
