#!/usr/bin/env python3
"""Numbers from a meet_replay JSONL: commits/parts per epoch, arrivals vs t_meet, go_to_P reasons,
worst bundle slack while apart, regions done after each part, link-down time.
usage: meet_summary.py <replay.jsonl> [...]"""
import json, sys
from collections import defaultdict

for path in sys.argv[1:]:
    ev, st, links = [], defaultdict(list), []
    for line in open(path):
        d = json.loads(line)
        t = d.get('type')
        if t == 'event': ev.append(d)
        elif t == 'state': st[d['robot']].append(d)
        elif t == 'link': links.append(d)
    print(f'== {path}')
    parts = [e for e in ev if e['what'] == 'meet_part']
    by_epoch = defaultdict(list)
    for e in parts: by_epoch[e['data']['epoch']].append(e)
    for ep in sorted(by_epoch):
        ps = by_epoch[ep]
        hows = {e['robot']: e['data']['how'] for e in ps}
        hashes = {e['data']['hash'] for e in ps}
        tm = ps[0]['data']['t_meet']
        print(f'  epoch {ep}: part t={min(e["t"] for e in ps):.1f} by {hows}, one hash={len(hashes)==1}, t_meet={tm}')
        arr = [e for e in ev if e['what'] == 'meet_arrive' and e['data']['epoch'] == ep]
        for e in arr: print(f'    arrive {e["robot"]} t={e["t"]:.1f} early_s={e["data"]["early_s"]}')
        for e in ev:
            if e['what'] == 'steer' and e['data']['what'].startswith('go_to_P') and ps[0]['t'] <= e['t'] <= tm + 200:
                print(f'    {e["robot"]} {e["data"]["what"]} t={e["t"]:.1f} t_left={e["data"]["t_left"]} way={e["data"]["way_to_P"]}')
        nxt = min([p['t'] for p in parts if p['data']['epoch'] > ep] or [1e18])
        done = [e for e in ev if e['what'] == 'region_done' and ps[0]['t'] <= e['t'] < nxt]
        print(f'    regions done after this part (before next): {len(done)}')
    # time split per robot per meeting being headed to (state lines, 1 s each): exploring / to P / at P / idle
    kind = {'region': 'explore', 'mapping': 'explore', 'to_P': 'to_P', 'to_P_back': 'to_P', 'at_P': 'at_P', 'idle': 'idle'}
    print('  time split (s) per robot per epoch [explore / to_P / at_P / idle]  (REPLAY: static map, planner-only motion)')
    for r in sorted(st):
        split = defaultdict(lambda: defaultdict(int))
        for x in st[r]: split[x['epoch']][kind.get(x['mode'], 'idle')] += 1
        print('    ' + r + ': ' + '; '.join(f'e{e} {d["explore"]}/{d["to_P"]}/{d["at_P"]}/{d["idle"]}' for e, d in sorted(split.items())))
    for r, ss in st.items():
        sl = [s['slack'] for s in ss if s['meet'] == 'apart' and s['mode'] in ('region', 'mapping') and s['slack'] is not None and s['slack'] < 1e17]
        if sl: print(f'  {r}: min bundle slack while on a region {min(sl):.1f} s (n={len(sl)})')
    # repeated meetings: parts less than 60 s apart (the old loop: every 27.5 s = stand 25 s + agreement)
    pt = sorted({round(min(e['t'] for e in by_epoch[k]), 1) for k in by_epoch})
    gaps = [b - a for a, b in zip(pt, pt[1:])]
    print(f'  meetings parted: {len(pt)}; gaps between parts: {[round(g, 1) for g in gaps]}; '
          f'repeated (gap < 60 s): {sum(g < 60 for g in gaps)}')
    missed = [e for e in ev if e['what'] in ('meet_missed', 'meet_default')]
    print(f'  missed/default events: {len(missed)}')
    # link lines are changes only
    downs = [l for l in links if not l['up']]
    print(f'  link changes: {len(links)}, link-down events: {len(downs)}'
          + ''.join(f'\n    down {l["a"]}-{l["b"]} t={l["t"]}' for l in downs))
