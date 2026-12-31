#!/usr/bin/env python3
"""baseline_results.py RUN_FOLDER [--evaluation DIR] [--length SECONDS] [--mesh FILE] [--map FILE] [--fence FILE] [--json FILE] [--lines]

The results of one finished run in Gazebo or in the HERCULES town or city, of our method or of a baseline planner (exploration/baselines), from the files of
its folder. Nothing is changed, no simulator and no ROS is needed.

The 14 pass lines of exploration/evaluation (judge_run.py) are the pass lines of OUR method. They are not the comparison:
a baseline that does not meet one is not left out and not run again. So this program prints three parts.
  1. Is the run valid?  Machine and environment only: how it ended, its speed, the start check, programs of the
     environment that died. A planner that died by itself is a result, not a reason to leave the run out.
  2. Results, the same for every method: distance, contacts, falls, standing, corrected position, registrations and
     frames between robots, when the robots were aligned, bytes over the link, the border.
  3. What only our method has (lines 2, 4, 5 and 6: the gathering and the first auction). Not part of a comparison.
     --lines prints the 14 lines of a run of our method, with judge_run.py's own functions and in its own words.

Contacts, falls, dead programs, corrected position, registrations, frames, the border and the standing seconds are computed
by the functions of exploration/evaluation, so both programs give the same numbers. That folder is in the repository from
3929accd on (read with 26e8e000); --evaluation (or SKID_EVALUATION_DIR) names it when this tree does not have it.

Town and city: contacts, the drone's border and what belongs to that simulator (its delay, lost samples, readers of the ground
truth) are computed by exploration/evaluation/hercules. A delay of 0.5 s or more makes a run not usable, for every method.

Standing is counted here in one way for every method, because a baseline has no auction and no region:
  from the robot's first goal to the end, the standing seconds of evaluation/common/standing.py (10 s within 0.25 m, real
  turns not counted), split into "with a goal" (the newest goal is at most GOAL_AGE_S old and more than GOAL_FAR_M from the
  robot) and "without a goal". The sum does not depend on these two numbers. Line 12 of our method stays as it is and is
  printed beside it for a run of our method.
Exit code: 0, or 2 when nothing could be read."""
import argparse
import bisect
import csv
import itertools
import json
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
GOAL_AGE_S, GOAL_FAR_M = 5.0, 0.5
EVERY_S = 10.0
DROP_S = 5.0
# a program whose name holds one of these belongs to a method (planner, cooperation); every other one to the environment
METHOD_PROGRAMS = ('gbplanner', 'mggplanner', 'mgg_', 'pci_general', 'heha', 'planner_node', 'mapping_node', 'waypoint_converter',
                   'cute', 'tare', 'coop', 'rssi_inlet')
GOAL_LOGS = ('%s_gbplanner_waypoints.jsonl', '%s_heha_bridge.jsonl')   # our bridges and MGGPlanner; HEHA
TARE_LOG = '%s_lookahead.jsonl'                                        # TARE, M-TARE, MUI-TARE: at most one line a second
TITLE = {'ours': 'our method', 'mgg': 'baseline MGGPlanner', 'heha': 'baseline HEHA', 'tare': 'baseline TARE (each robot alone)',
         'mtare': 'baseline M-TARE', 'muitare': 'baseline MUI-TARE'}
# what each method sends over the link beside the environment's own names; for HEHA the names end in the receiver
OWN_NAMES = {'mgg': ('mgg_graph',), 'heha': ('heha_odom_to_', 'heha_scan_to_', 'heha_wp_to_'),
             'mtare': ('mtare_exploration_info', 'mtare_position'), 'muitare': ('muitare_state_to_', 'muitare_active_to_', 'muitare_plan_to_')}


def evaluation(folder, simulator='gazebo'):
    """the modules of exploration/evaluation for the runs of one simulator, by name"""
    folder = folder or os.environ.get('SKID_EVALUATION_DIR') or os.path.join(HERE, '..', '..', 'evaluation')
    if not os.path.exists(os.path.join(folder, 'common', 'records.py')):
        raise SystemExit('exploration/evaluation is not at %s: it is in the repository from 3929accd on. Name it with --evaluation or '
                         'SKID_EVALUATION_DIR.' % os.path.abspath(folder))
    sys.path[:0] = [os.path.join(folder, d) for d in ('common', simulator, '')]
    sys.modules.pop('judge', None)      # each simulator has a module of this name
    sys.dont_write_bytecode = True
    import corrected, frames, health, judge, judge_run, records, registrations, standing, team   # noqa: E401
    E = dict(corrected=corrected, frames=frames, health=health, judge=judge, judge_run=judge_run, records=records,
             registrations=registrations, standing=standing, team=team)
    if simulator == 'hercules':
        import border, contact, simulator as hercules   # noqa: E401
        E.update(contact=contact.contact, border=border.border, hercules=hercules)
    else:
        import contacts
        E.update(contact=contacts.judge, border=judge.border)
    return E


def method_of(env, robots):
    """('ours' | 'mgg' | 'heha' | 'tare' | 'mtare' | 'muitare', {robot: planner}, how the frames between robots are known: 'merge' | 'gt' |
    'offsets'). The TARE family has one planner name, tare; SKID_BASELINE_TEAM says which of the three it is. M-TARE's planners take the
    teammates' places from the start poses; the environment's own frames between robots are judged for it as for every method."""
    planner = {r: env.get('SKID_R%s_PLANNER' % r[5:], env.get('SKID_PLANNER', '')) for r in robots}
    for name in ('mgg', 'heha'):
        if name in planner.values():
            return name, planner, env.get('SKID_%s_FRAMES' % name.upper(), 'merge')
    if 'tare' in planner.values():
        team = env.get('SKID_BASELINE_TEAM', 'off')
        return team if team in ('mtare', 'muitare') else 'tare', planner, 'merge'
    return 'ours', planner, 'merge'


def goals(run, r):
    """[(t, goal xyz, pose xyz)] in the robot's own map, from the log of whatever gave its goals. The TARE family's record has x and y only
    (z is 0 here for both), in the planner's frame: the robot's own map, for M-TARE the scene's"""
    out = []
    for name in GOAL_LOGS:
        for e in run.jl(name % r):
            if e.get('event') == 'waypoint' and e.get('wp') and e.get('pose'):
                out.append((e['sim_s'], e['wp'][:3], e['pose'][:3]))
    for e in run.jl(TARE_LOG % r):
        if e.get('waypoint') and e.get('robot'):
            out.append((e['t'], e['waypoint'][:2] + [0.], e['robot'][:2] + [0.]))
    return sorted(out)


def standing_by_goal(E, run, r):
    """the standing seconds from the first goal on: with a goal, without one; None: the robot never had a goal"""
    S, G = E['standing'], goals(run, r)
    if not G:
        return None
    t, p = run.track(r)
    if len(t) < 20:
        raise E['records'].Missing('ground truth of %s' % r)
    t, place, yaw = list(t), [tuple(q[:2]) for q in p], list(p[:, 5])
    first, last = math.ceil(G[0][0]), int(t[-1])
    seconds, every = S.seconds(t, place, first, last, yaw), S.seconds(t, place, first, last)
    k = 3 if run.platform[r] == 'drone' else 2
    times = [g[0] for g in G]

    def has_goal(x):
        i = bisect.bisect_right(times, x + 1e-6) - 1
        return i >= 0 and x - times[i] <= GOAL_AGE_S and E['records'].distance(G[i][1][:k], G[i][2][:k]) > GOAL_FAR_M
    with_goal = {x for x in seconds if has_goal(x)}
    out = dict(first_goal_s=G[0][0], last_s=last, with_goal=with_goal, without_goal=seconds - with_goal, with_turns_counted=len(every),
               at_the_end=last in seconds)
    radio = [e for e in run.jl('%s_rssi_inlet.jsonl' % r) if e.get('event') == 'state']
    if radio:      # our method's written waits (the hold at the anchor, the wait phases of the radio stage), named beside the numbers
        waits = S.Last([(e['sim_s'], e.get('arrival_mode', 0) == 1 or e.get('wait_phase') in ('group', 'dwell') or e.get('whole_team_phase') == 'holding')
                        for e in radio], 3)
        out['in_a_written_wait'] = {x for x in seconds if waits(x)}
    return out


def distance_travelled(run, r):
    t, p = run.track(r)
    p = p[t >= DROP_S]
    return float(np.linalg.norm(np.diff(p[:, :3], axis=0), axis=1).sum()) if len(p) > 1 else 0.


def frames_between(E, run):
    """per directed pair (r, q): when r first held q's frame, and q's place in r's frame every 10 s from then to the end"""
    F, out = E['frames'], {}
    for r, q in itertools.permutations(run.robots, 2):
        published = F._published(run, r)
        first = next((e['replay_time'] for e in published if q in e['frames']), None)
        if first is None:
            out[r, q] = None
            continue
        looks = [(t, F._at(published, t).get(q)) for t in np.arange(first, run.end, EVERY_S)]
        e = [F._error(run, r, q, f, t)[0] for t, f in looks if f is not None]
        worst = int(np.argmax(e))
        out[r, q] = dict(first_s=first, median_m=float(np.median(e)), largest_m=e[worst], largest_at_s=float(looks[worst][0]), at_the_end_m=e[-1])
    return out


def link_bytes(run):
    """{log: {name: [messages, bytes, messages delivered, bytes delivered]}}"""
    out = {}
    for log in ('link_log.csv', 'heha_link_log.csv'):
        if not run.has(log):
            continue
        names = out.setdefault(log, {})
        for m in csv.DictReader(open(run.path_to(log))):
            try:
                n, ok = int(m['bytes']), m['delivered'] == '1'
            except (KeyError, ValueError, TypeError):
                continue
            v = names.setdefault(m['name'], [0, 0, 0, 0])
            v[0], v[1], v[2], v[3] = v[0] + 1, v[1] + n, v[2] + ok, v[3] + n * ok
    return out


def exchanged(run, method, env):
    """Did the robots exchange what the method needs? [(what, yes | no, words)]"""
    rows = [m for log in ('link_log.csv', 'heha_link_log.csv') if run.has(log) for m in csv.DictReader(open(run.path_to(log))) if m.get('delivered') == '1']
    got = {(m['src'], m['dst'], m['name']) for m in rows}
    if method == 'heha':
        team = [r for r in env.get('SKID_HEHA_TEAM', '').split(',') if r]
        server = env.get('SKID_HEHA_SERVER', team[0] if team else '')
        out = []
        for r in team:
            if r != server:
                ok = (r, server, 'heha_scan_to_' + server) in got and (server, r, 'heha_wp_to_' + r) in got
                out.append(('%s and the server %s: scans up, goals down' % (run.name.get(r, r), run.name.get(server, server)), ok))
        return out
    if method in ('tare', 'mtare', 'muitare'):
        team = [r for r in env.get('SKID_BASELINE_TEAM_ROBOTS', '').split(',') if r]
        if method == 'tare' or env.get('SKID_BASELINE_TEAM_LINK') != 'relay':
            return []           # nothing of the method goes over the link
        if method == 'mtare':
            return [('%s to %s: %s' % (run.name.get(a, a), run.name.get(b, b), n), (a, b, n) in got)
                    for a, b in itertools.permutations(team, 2) for n in OWN_NAMES['mtare']]
        server = env.get('SKID_BASELINE_TEAM_SERVER', team[0] if team else '')
        # the plan itself is sent only after two maps were merged: not asked here, its bytes are in the method's own
        return [('%s and the server %s: its state up, the merge stage\'s word down' % (run.name.get(r, r), run.name.get(server, server)),
                 (r, server, 'muitare_state_to_' + server) in got and (server, r, 'muitare_active_to_' + r) in got) for r in team if r != server]
    name = 'mgg_graph' if method == 'mgg' else 'keyframe'
    robots = [r for r in env.get('SKID_MGG_ROBOTS', '').split(',') if r] if method == 'mgg' else run.robots
    return [('%s to %s: %s' % (run.name.get(a, a), run.name.get(b, b), name), (a, b, name) in got) for a, b in itertools.permutations(robots, 2)]


def outside_goals(E, run, r, polygon):
    """(goals outside the border, goals): each goal brought into the world with the robot's odometry frame"""
    P = np.asarray(polygon, float)
    d, n, G = np.roll(P, -1, 0) - P, 0, goals(run, r)
    in_scene = method_of(run.env, run.robots)[0] == 'mtare' and run.has(TARE_LOG % r)      # its planners' shared frame is the scene's
    for _, wp, _ in G:
        w = np.asarray(wp[:2]) if in_scene else (run.W[r] @ np.r_[wp, 1.0])[:2]
        n += bool(((d[:, 0] * (w[1] - P[:, 1]) - d[:, 1] * (w[0] - P[:, 0])) / np.linalg.norm(d, axis=1)).min() <= 0)
    return n, len(G)


def died(E, run):
    """(programs of the environment, programs of a method) that died before the stop, and those that died while the run closed (named only);
    as evaluation/common/health.py finds them"""
    names, closing = E['health'].died(run)
    mine = [n for n in names if any(k in n for k in METHOD_PROGRAMS)]
    return [n for n in names if n not in mine], mine, closing


def machine(run):
    """facts about the machine, when the run folder has them; a person decides"""
    out = []
    if run.has('machine.csv'):
        rows = list(csv.DictReader(open(run.path_to('machine.csv'))))
        temps = [float(x['package_c']) for x in rows if (x.get('package_c') or '').replace('.', '', 1).isdigit()]
        if temps:
            out.append('package temperature at most %.0f C (%d readings)' % (max(temps), len(temps)))
        offline = sorted({x.get('offline', '') for x in rows} - {''})
        if offline:
            out.append('cores offline: %s' % ', '.join(offline))
    if run.has('machine_watch.log'):
        out.append('machine_watch.log has %d lines' % len([x for x in open(run.path_to('machine_watch.log')) if x.strip()]))
    return out


def missing(e):
    """the words of a Missing: from 26e8e000 on they begin with 'missing: ' or 'empty: ' themselves"""
    text = str(e)
    return text if text.startswith(('missing: ', 'empty: ')) else 'missing: ' + text


def spans(E, x):
    return E['standing'].spans(x)


def collect(E, run, options):
    """everything, as a dict that can be written as JSON; the rows of the evaluation's own functions are kept as they are"""
    R, env = E['records'], run.env
    method, planner, frames = method_of(env, run.robots)
    whole = R.whole(run, options)
    tried = R.tried
    out = dict(run=run.path, scene=run.scene, method=method, planners=planner, frames=frames, simulated_s=run.end, start_s=run.start,
               length_s=run.end - run.start, as_long_as_needed=whole, names=run.name)
    # 1. valid?
    environment, of_method, closing = died(E, run)
    check = run.text('check_start.txt') if run.has('check_start.txt') else None
    out['valid'] = dict(
        ended=run.exit.get('reason', 'not recorded'), speed='' if 'hercules' in E else tried(8, E['judge'].speed, run, options)[0]['value'], speed_cap=run.exit.get('sim_rtf_cap', ''),
        start_check=None if check is None else dict(ok='START OK' in check, fails=len(re.findall(r'^FAIL', check, re.M))),
        environment_programs_died=environment, died_while_closing=closing, machine=machine(run))
    if 'hercules' in E:     # its simulator does not wait for the stack
        out['valid']['simulator'] = [x for line, part in ((8, E['hercules'].delay), (7, E['hercules'].samples), (7, E['hercules'].readers),
                                                          (7, E['hercules'].floor)) for x in tried(line, part, run, options)]
    # 2. results
    out['method_programs_died'] = of_method
    out['distance_m'] = {r: distance_travelled(run, r) for r in run.robots}
    out['rows'] = dict(contacts=tried(10, E['contact'], run, options), falls=tried(7, E['health'].falls, run, options, DROP_S),
                       corrected=tried(11, E['corrected'].judge, run, options), border=[R.row(14, '', note='no border in this scene')] if run.scene == 'town' else tried(14, E['border'], run, options),
                       registrations=[] if frames != 'merge' else tried(3, E['registrations'].judge, run, options))
    out['standing'] = {}
    for r in run.robots:
        try:
            s = standing_by_goal(E, run, r)
        except R.Missing as e:
            s = missing(e)
        out['standing'][r] = s
    try:
        out['frames_between'] = None if frames != 'merge' else {'%s %s' % k: v for k, v in frames_between(E, run).items()}
    except R.Missing as e:
        out['frames_between'] = missing(e)
    out['link'] = link_bytes(run)
    out['exchanged'] = exchanged(run, method, env) if run.has('link_log.csv') or run.has('heha_link_log.csv') else None
    fence = options.get('fence')
    out['goals_outside'] = None
    if fence:
        import yaml
        polygon = yaml.safe_load(open(fence))['keep_in']
        try:
            out['goals_outside'] = {r: outside_goals(E, run, r, polygon) for r in run.robots}
        except R.Missing as e:
            out['goals_outside'] = missing(e)
    return out


def say(E, run, A, out=print):
    name = run.name
    rows = lambda key: ['      %s%s' % ('' if x['answer'] in ('yes', '') else '[%s] ' % x['answer'], E['judge_run'].text(x)) for x in A['rows'][key]]
    out('%s in %s, %s; planners: %s' % (', '.join(name[r] for r in run.robots), A['scene'], TITLE[A['method']],
                                        ', '.join('%s %s' % (name[r], A['planners'][r]) for r in run.robots)))
    out('')
    out('1. Is the run valid? (machine and environment only; a person decides)')
    v = A['valid']
    out('   ended: %s' % v['ended'])
    out('   length: %.0f s simulated from the start at %.0f s%s' % (A['length_s'], A['start_s'], '' if A['as_long_as_needed'] else '  SHORTER THAN ASKED'))
    if 'simulator' not in v:
        out('   speed: %s%s' % (v['speed'] or 'not known', '; %s' % v['speed_cap'] if v['speed_cap'] else ''))
    for x in v.get('simulator', ()):
        out('   %s%s' % ('NOT USABLE, ' if x['line'] == 8 and x['answer'] == 'no' else '' if x['answer'] in ('yes', '') else '[%s] ' % x['answer'], E['judge_run'].text(x)))
    out('   start check: %s' % ('no record' if v['start_check'] is None else 'ok' if v['start_check']['ok'] and not v['start_check']['fails'] else
                                '%d FAIL lines%s' % (v['start_check']['fails'], '' if v['start_check']['ok'] else ', no START OK')))
    out('   programs of the environment that died: %s' % (', '.join(v['environment_programs_died']) or 'none'))
    if v['died_while_closing']:
        out('   died while the run closed (does not count): %s' % ', '.join(v['died_while_closing']))
    out('   machine: %s' % ('; '.join(v['machine']) or 'no record in the run folder'))
    out('')
    out('2. Results (the same for every method)')
    out('   programs of the method that died: %s' % (', '.join(A['method_programs_died']) or 'none'))
    out('   distance: %s' % ', '.join('%s %.0f m' % (name[r], A['distance_m'][r]) for r in run.robots))
    out('   explored space: not computed here; exploration/evaluation/explored_volume/scan_volume.py gives it from keyframes/ (E_surf, some minutes)')
    for title, key in (('contacts (the scene\'s %s against the body)' % ('boxes' if run.simulator == 'hercules' else 'mesh'), 'contacts'), ('falls', 'falls'), ('corrected position against the truth', 'corrected')):
        out('   %s' % title)
        for line in rows(key):
            out(line)
    out('   standing, from the first goal to the end (a goal: at most %g s old and more than %g m away)' % (GOAL_AGE_S, GOAL_FAR_M))
    for r in run.robots:
        s = A['standing'][r]
        if s is None or isinstance(s, str):
            out('      %s: %s' % (name[r], s or 'never had a goal'))
            continue
        w, n = s['with_goal'], s['without_goal']
        text = '      %s: %d s in all; with a goal %d s (%s); without a goal %d s (%s); first goal at %.0f s' % (
            name[r], len(w) + len(n), len(w), spans(E, w), len(n), spans(E, n), s['first_goal_s'])
        if 'in_a_written_wait' in s:
            text += '; of all, in a written wait of our gathering %d s' % len(s['in_a_written_wait'])
        out(text + '; with turns counted %d s%s' % (s['with_turns_counted'], '; STANDS at the end' if s['at_the_end'] else ''))
    if A['frames'] != 'merge':
        out('   registrations and frames between robots: do not apply, the frames are given (%s)' % A['frames'])
    else:
        out('   registrations between robots')
        for line in rows('registrations'):
            out(line)
        out('   a teammate\'s place in a robot\'s frame, every %g s from the first frame it held to the end' % EVERY_S)
        F = A['frames_between']
        if isinstance(F, str):
            out('      %s' % F)
        else:
            for (r, q) in itertools.permutations(run.robots, 2):
                f = F['%s %s' % (r, q)]
                out('      %s in the frame of %s: %s' % (name[q], name[r], 'never in its frame' if f is None else
                    'from %.0f s; median %.2f, largest %.2f m at %.0f s, at the end %.2f m' % (f['first_s'], f['median_m'], f['largest_m'], f['largest_at_s'], f['at_the_end_m'])))
            held = [max([F['%s %s' % (r, q)]['first_s'] for q in run.robots if q != r]) if all(F['%s %s' % (r, q)] for q in run.robots if q != r) else None for r in run.robots]
            out('      every robot held every teammate: %s' % ('never' if None in held else 'from %.0f s' % max(held)))
    out('   over the link')
    if A['exchanged'] is None:
        out('      no record')
    else:
        missing = [what for what, ok in A['exchanged'] if not ok]
        out('      exchanged what the method needs: %s' % ('nothing of it goes over the link' if not A['exchanged'] else 'yes, %d ways' % len(A['exchanged']) if not missing else 'NOT ' + '; '.join(missing)))
        for log, names in A['link'].items():
            own = OWN_NAMES.get(A['method'], ())
            mine = [v for k, v in names.items() if any(k.startswith(o) for o in own)]
            total = [sum(v[i] for v in names.values()) for i in range(4)]
            text = '      %s: %d messages, %.1f MB sent; %d, %.1f MB delivered' % (log, total[0], total[1] / 1e6, total[2], total[3] / 1e6)
            if own:
                text += '; of these the method\'s own (%s): %.1f MB sent, %.1f MB delivered' % (', '.join(own), sum(v[1] for v in mine) / 1e6, sum(v[3] for v in mine) / 1e6)
            out(text)
            pose = names.get('coop_self')    # a baseline run: the poses of teammate_pose_link.py for the environment's teammate crop
            if pose and own:
                out('         teammates\' poses for the environment\'s crop (coop_self), not the method\'s: %d messages, %.3f MB sent; %d, %.3f MB delivered' % (pose[0], pose[1] / 1e6, pose[2], pose[3] / 1e6))
        if 'heha_link_log.csv' in A['link']:
            out('      a lower bound: with the ideal link the teammates\' poses for the mask are read directly and not counted')
    out('   the border')
    for line in rows('border'):
        out(line)
    G = A['goals_outside']
    if isinstance(G, dict):
        out('      goals outside it: %s' % ', '.join('%s %d of %d' % (name[r], G[r][0], G[r][1]) for r in run.robots))
    out('')
    out('3. Only our method has the gathering and the first auction (lines 2, 4, 5 and 6): not part of a comparison%s' % (
        '' if A['method'] == 'ours' else '; this run has none'))


def lines_of_ours(E, run, options, out=print):
    """the 14 lines of a run of our method, by the evaluation's own table"""
    return E['judge_run'].report(E['judge'].judge(run, options), run.simulator, out)


def plain(v):
    if isinstance(v, dict):
        return {str(k): plain(x) for k, x in v.items()}
    if isinstance(v, (set, frozenset)):
        return sorted(v)
    if isinstance(v, (list, tuple)):
        return [plain(x) for x in v]
    if isinstance(v, (np.floating, np.integer)):
        return v.item()
    return v


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('run')
    p.add_argument('--evaluation', help='exploration/evaluation, when it is not in this tree')
    p.add_argument('--length', type=float, default=1000.)
    p.add_argument('--mesh', help='the mesh of the scene, when it lies elsewhere')
    p.add_argument('--map', help='the map of a HERCULES scene (default: map.json of the run)')
    p.add_argument('--fence', help='the border, when another than the scene\'s own counts')
    p.add_argument('--json', help='write the numbers to this file too')
    p.add_argument('--lines', action='store_true', help='for a run of our method: its 14 lines, as judge_run.py prints them')
    a = p.parse_args(argv)
    E = evaluation(a.evaluation)
    R = E['records']
    if not os.path.exists(os.path.join(a.run, 'exit_reason.txt')):
        print('nothing is read: no exit_reason.txt in %s. The run is still going on, or it was cut off before it could end' % a.run)
        return 2
    try:
        run = R.Run(a.run)
        run.end
    except R.Missing as e:
        print('nothing can be read in %s: %s' % (a.run, missing(e)))
        return 2
    if run.simulator != 'gazebo':
        E = evaluation(a.evaluation, run.simulator)
    # the scene fence is the campus scene's (one file for the Gazebo package). The other Gazebo scenes have no border; the city's is a wall that
    # the ground robots cannot cross, and evaluation/hercules/border.py reads its own file for the drone
    fence = a.fence or (os.path.join(HERE, '..', '..', 'envs', 'gazebo', 'ros1', 'config', 'scene_fence.yaml') if run.scene == 'campus' else '')
    options = dict(length_s=a.length, mesh=a.mesh, map=a.map, fence=fence if os.path.exists(fence) else None)
    if a.lines:
        if method_of(run.env, run.robots)[0] != 'ours':
            print('--lines is for a run of our method: the 14 lines are its pass lines, not a baseline\'s')
            return 2
        lines_of_ours(E, run, dict(options, fence=a.fence))
        return 0
    A = collect(E, run, options)
    say(E, run, A)
    if a.json:
        with open(a.json, 'w') as f:
            json.dump(plain(A), f, indent=1)
    return 0


if __name__ == '__main__':
    sys.exit(main())
