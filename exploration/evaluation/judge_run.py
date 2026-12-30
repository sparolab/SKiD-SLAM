#!/usr/bin/env python3
"""judge_run.py RUN_FOLDER [--length SECONDS] [--mesh FILE] [--map FILE] [--fence FILE]

Judges one finished run by the 14 lines of README.md (common/records.py, LINES), from the files of its folder; nothing is changed and no simulator is needed.
Exit 0: no line failed and none is left open for want of a record. 1: a line failed. 2: none failed, but something is not shown.
Exit 0 does NOT mean that all 14 lines passed: the last output line names what a person has to look at and what is not measured.
--length: seconds the run must have (1000)."""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, 'common'))
from records import ANSWERS, LINES, Missing, Run, words  # noqa: E402


def answer_of(rows):
    """no if one row is no, else the worst of the others; '' if only reports, None without any row"""
    said = [r['answer'] for r in rows if r['answer']]
    return min(said, key=ANSWERS.index) if said else ('' if rows else None)


def text(r):
    return ' | '.join(x for x in (r['value'], 'limit ' + r['limit'] if r['limit'] else '', r['note']) if x)


def report(rows, simulator='gazebo', out=print):
    """prints the lines and what stands beside them; returns the exit code"""
    answers = {}
    for n in LINES:
        mine = [r for r in rows if r['line'] == n]
        a = answer_of(mine)
        answers[n] = a = 'not shown' if a is None else a
        out('%2d  %-12s %s' % (n, {'': 'does not apply', 'no': 'NO'}.get(a, a), words(n, simulator)))
        for r in mine:
            out('      %s%s' % ('' if r['answer'] in (a, '') else '[%s] ' % r['answer'], text(r)))
    for name in dict.fromkeys(r['line'] for r in rows if r['line'] not in LINES):
        out('%s' % name)
        for r in rows:
            if r['line'] == name:
                out('      %s%s' % (r['answer'] + ': ' if r['answer'] else '', text(r)))
    which = lambda a: ', '.join(str(n) for n in LINES if answers[n] == a)
    parts = ['LINES FAILED: ' + which('no') if which('no') else 'no line failed']
    parts += ['%s: %s' % (a, which(a)) for a in ('not shown', 'by hand', 'not measured') if which(a)]
    parts += ['does not apply: ' + which('')] if which('') else []
    out('; '.join(parts))
    return 1 if which('no') else 2 if which('not shown') else 0


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('run')
    p.add_argument('--length', type=float, default=1000.)
    p.add_argument('--mesh', help='the mesh of a Gazebo scene, when it lies elsewhere')
    p.add_argument('--map', help='the map of a HERCULES scene (default: map.json of the run)')
    p.add_argument('--fence', help='the border, when another than the scene\'s own counts')
    a = p.parse_args(argv)
    if not os.path.exists(os.path.join(a.run, 'exit_reason.txt')):
        print('nothing is judged: no exit_reason.txt in %s. The run is still going on, or it was cut off before it could end' % a.run)
        return 2
    try:
        run = Run(a.run)
        end = run.end
    except Missing as e:
        print('nothing can be judged in %s: %s' % (a.run, e))
        return 2
    if len(run.robots) < 2:
        print('nothing can be judged in %s: the lines are about a team, and this run has %d robot' % (a.run, len(run.robots)))
        return 2
    sys.path.insert(0, os.path.join(HERE, run.simulator))
    import judge
    print('%s in %s, %s, %.0f s simulated' % (', '.join(run.name[r] for r in run.robots), run.scene, 'Gazebo' if run.simulator == 'gazebo' else 'HERCULES', end))
    return report(judge.judge(run, dict(length_s=a.length, mesh=a.mesh, map=a.map, fence=a.fence)), run.simulator)


if __name__ == '__main__':
    sys.exit(main())
