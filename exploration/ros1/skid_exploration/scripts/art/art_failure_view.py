#!/usr/bin/env python3
"""art_failure_view.py FILE.npz [graph.bin]   what ART had when it found no way (SKID_ART_FAILURE_DUMP_S): the ground round the start as
text, and, with the graph written at about the same time, whether start and goal hang together in it. Reads only."""
import collections
import struct
import sys

import numpy as np

CHECKED = 1


def read_graph(path):
    b = open(path, 'rb').read()
    if b[:9] != b'ARTGRAPH1':
        raise ValueError('not a graph file: %s' % path)
    n, m, s, g = struct.unpack_from('<4i', b, 9)
    v = np.frombuffer(b, np.dtype([('pose', '<f4', 7), ('component', '<i4'), ('valid', 'u1')]), n, 25)
    e = np.frombuffer(b, np.dtype([('a', '<i4'), ('b', '<i4'), ('valid', 'u1')]), m, 25 + 33 * n)
    k = np.frombuffer(b, '<i4', s + g, 25 + 33 * n + 9 * m)
    return v, e, k[:s], k[s:]


def components(n, edges):
    parent = list(range(n))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for a, b in edges:
        parent[root(a)] = root(b)
    return [root(i) for i in range(n)]


def picture(z, res, x0, y0, start, half=3.0):
    """rows from +y to -y; heights over the start's ground: . within 0.05 m, + and - within 0.15 m, # more, blank unknown, S the start"""
    k, si, sj = int(half / res), int(round((start[0] - x0) / res)), int(round((start[1] - y0) / res))
    out = []
    for j in range(sj + k, sj - k - 1, -1):
        line = ''
        for i in range(si - k, si + k + 1):
            d = float(z[i, j]) - start[2] if 0 <= i < z.shape[0] and 0 <= j < z.shape[1] else float('nan')
            line += 'S' if (i, j) == (si, sj) else ' ' if d != d else '.' if abs(d) <= .05 else ('+' if d > 0 else '-') if abs(d) <= .15 else '#'
        out.append(line)
    return out


def main():
    f = np.load(sys.argv[1])
    print('reason %s, start (%.2f, %.2f, %.2f), target (%.2f, %.2f)' % (f['reason'], *f['start'][:3], *f['target'][:2]))
    print('\n'.join(picture(f['z'].astype(float), float(f['res']), float(f['x0']), float(f['y0']), f['start'])))
    print('layers of ART\'s own map:', [k for k in f.files if k.startswith('art_')])
    if len(sys.argv) > 2:
        v, e, s, g = read_graph(sys.argv[2])
        print('%d poses (%d checked), %d ways (%d checked)' % (len(v), v['valid'].sum(), len(e), e['valid'].sum()))
        for name, w in (('all ways', e), ('checked ways only', e[e['valid'] == CHECKED])):
            c = components(len(v), zip(w['a'].tolist(), w['b'].tolist()))
            size = collections.Counter(c)
            print('%s: %d separate parts; start in a part of %s, goal in a part of %s, together: %s' % (
                name, len(size), [size[c[i]] for i in s if i >= 0], [size[c[i]] for i in g if i >= 0], any(c[i] == c[j] for i in s for j in g if min(i, j) >= 0)))


if __name__ == '__main__':
    main()
