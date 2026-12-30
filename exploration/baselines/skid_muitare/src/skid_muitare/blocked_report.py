"""What a run's records say about cells a robot's own navigation gave up on (not in the paper; the safety fix
SKID_BASELINE_TEAM_CELL_BLOCK): every verdict with what stood beside it, per robot, and the server's last word.
Reads <run folder>/<robot>_muitare_agent.jsonl and muitare_server.jsonl; no ROS."""
import glob
import json
import os


def read(path):
    out = []
    try:
        with open(path) as f:
            for line in f:
                try:
                    out.append(json.loads(line))
                except ValueError:
                    pass                      # a line cut off by the run's end
    except OSError:
        pass
    return out


def summary(folder):
    """{'robots': {name: {'verdicts': [record], 'cells': n, 'plans': n, 'unreachable_plans': n}}, 'server': last
    planned record or None}. unreachable_plans: plans passed on while the navigation said UNREACHABLE (the records
    beside every plan: one per second)."""
    robots = {}
    for path in sorted(glob.glob(os.path.join(folder, '*_muitare_agent.jsonl'))):
        rows = read(path)
        verdicts = [r for r in rows if r.get('event') in ('disc', 'goal_in_disc')]
        plans = [r for r in rows if 'route_points' in r]
        robots[os.path.basename(path)[:-len('_muitare_agent.jsonl')]] = {
            'verdicts': verdicts, 'cells': sum(bool(v.get('new')) for v in verdicts), 'plans': len(plans),
            'unreachable_plans': sum((p.get('nav') or {}).get('state') == 'UNREACHABLE' for p in plans),
            'unreachable_in_disc_plans': sum((p.get('nav') or {}).get('state') == 'UNREACHABLE' and bool(p.get('nav_goal_in_disc')) for p in plans)}
    planned = [r for r in read(os.path.join(folder, 'muitare_server.jsonl')) if r.get('planned')]
    return {'robots': robots, 'server': planned[-1] if planned else None}


def text(s):
    def p(v):
        return 'none' if v is None else ', '.join('%.1f' % x for x in v)
    lines = ['cells a robot\'s own navigation gave up on (not in the paper; SKID_BASELINE_TEAM_CELL_BLOCK):']
    if not s['robots']:
        lines.append('  no helper record in this folder')
    for name, r in sorted(s['robots'].items()):
        kinds = [v['event'] for v in r['verdicts']]
        lines.append('  %s: verdicts %d (new discs %d, UNREACHABLE with the goal inside an old disc %d), cells blocked %d; '
                     'plans passed on %d, of them while UNREACHABLE %d (goal inside a disc %d)'
                     % (name, len(kinds), kinds.count('disc'), kinds.count('goal_in_disc'), r['cells'], r['plans'],
                        r['unreachable_plans'], r['unreachable_in_disc_plans']))
        for v in r['verdicts']:
            nav = v.get('nav') or {}
            done = ('cell at %s blocked%s' % (p(v['cell_blocked']), '' if v.get('new') else ' (already)')) if v.get('cell_blocked') else 'no cell blocked: %s' % v.get('why_not')
            lines.append('    %.1f s %s, disc at %s: %s | navigation %s, goal %s at %s | planner: waypoint %s, lookahead %s | route: first points %s'
                         % (v.get('t', 0.0), 'new disc' if v['event'] == 'disc' else 'goal inside an old disc', p((v.get('disc') or [])[:2] or None), done,
                            nav.get('state'), nav.get('goal_id'), p(nav.get('goal')), p(v.get('waypoint')), p(v.get('lookahead')),
                            ' / '.join(p(q) for q in v.get('route_head') or []) or 'none'))
    server = s['server']
    if server is not None:
        lines.append('  server, last plan (%.1f s): blocked %s; exploring %s, targets %s, unreachable %s, of them with a way but blocked for all who have it %s'
                     % (server.get('t', 0.0), {k: len(v) for k, v in (server.get('blocked') or {}).items()} or 'none',
                        server.get('exploring'), server.get('targets'), server.get('unreachable'), server.get('blocked_out')))
    return '\n'.join(lines)
