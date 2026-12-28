#!/usr/bin/env python3
"""process_memory.py RUN PERIOD_S: every PERIOD_S (real time) the memory of each process of this run, into RUN/process_memory.csv (logging only).

A process belongs to the run when its environment has SKID_SCENE_RUN_ID=RUN. anon_mb is what the program holds itself, file_mb the
pages of files it has mapped; only anon_mb can show a leak. The rows named "container" are the whole container's: anon_mb, and as
file_mb the page cache, which grows with every log written and is given back when memory is needed. Ends when the run's
exit_reason.txt is there."""
import csv
import os
import sys
import time

FIELDS = {'RssAnon': 'anon_mb', 'RssFile': 'file_mb', 'RssShmem': 'shmem_mb', 'VmSwap': 'swap_mb'}


def status(pid, proc='/proc'):
    out = dict.fromkeys(FIELDS.values(), 0.0)
    for line in open('%s/%s/status' % (proc, pid)):
        key, _, value = line.partition(':')
        if key in FIELDS:
            out[FIELDS[key]] = round(int(value.split()[0]) / 1024.0, 1)
    return out


def label(command, space=''):
    """the node's name when roslaunch started it (its namespace is in the environment), else the program or its script"""
    name = [a[8:] for a in command if a.startswith('__name:=')]
    program = os.path.basename(command[0]) if command else '?'
    if program.startswith('python') or program in ('bash', 'sh'):
        program = next((os.path.basename(a) for a in command[1:] if not a.startswith('-')), program)
    return ('/'.join(filter(None, (space, name[0]))) if name else program), program


def of_run(run, proc='/proc'):
    marker = ('SKID_SCENE_RUN_ID=' + run).encode()
    for pid in filter(str.isdigit, os.listdir(proc)):
        try:
            environment = open('%s/%s/environ' % (proc, pid), 'rb').read().split(b'\0')
            if marker not in environment:
                continue
            space = [v[14:].decode().strip('/') for v in environment if v.startswith(b'ROS_NAMESPACE=')]
            command = [a.decode(errors='replace') for a in open('%s/%s/cmdline' % (proc, pid), 'rb').read().split(b'\0') if a]
            name, program = label(command, space[0] if space else '')
            yield dict(status(pid, proc), pid=int(pid), name=name, program=program)
        except (OSError, ValueError):       # ended meanwhile, or not ours to read
            continue


def container(root='/sys/fs/cgroup'):
    for path, anon, cache in ((root + '/memory.stat', 'anon', 'file'), (root + '/memory/memory.stat', 'total_rss', 'total_cache')):
        try:
            v = dict(line.split() for line in open(path))
            return dict(name='container', program='', pid=0, anon_mb=round(int(v[anon]) / 2 ** 20, 1), file_mb=round(int(v[cache]) / 2 ** 20, 1), shmem_mb=0.0, swap_mb=0.0)
        except (OSError, KeyError, ValueError):
            continue
    return None


def main():
    run, period = sys.argv[1].rstrip('/'), float(sys.argv[2])
    columns = ['wall_s', 'pid', 'name', 'program', 'anon_mb', 'file_mb', 'shmem_mb', 'swap_mb']
    with open(run + '/process_memory.csv', 'w', newline='') as f:
        out = csv.DictWriter(f, columns)
        out.writeheader()
        while not os.path.exists(run + '/exit_reason.txt'):
            now = int(time.time())
            for row in [container()] + sorted(of_run(run), key=lambda r: -r['anon_mb']):
                if row:
                    out.writerow(dict(row, wall_s=now))
            f.flush()
            time.sleep(period)


if __name__ == '__main__':
    main()
