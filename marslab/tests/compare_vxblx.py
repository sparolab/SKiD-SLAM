#!/usr/bin/env python3
"""Compare two voxblox TSDF layer files (.vxblx) block by block and voxel by voxel.

File format (voxblox io): varint message count, then varint-length-delimited protobuf
messages: one LayerProto followed by BlockProtos (voxel_data = 3 uint32 per TSDF voxel:
distance float bits, weight float bits, packed RGBA)."""
import struct, sys
import numpy as np


def varint(b, i):
    r = s = 0
    while True:
        c = b[i]; i += 1; r |= (c & 0x7F) << s; s += 7
        if c < 0x80: return r, i


def fields(msg):
    i, out = 0, {}
    while i < len(msg):
        key, i = varint(msg, i); f, wt = key >> 3, key & 7
        if wt == 0: v, i = varint(msg, i)
        elif wt == 1: v = msg[i:i + 8]; i += 8
        elif wt == 5: v = msg[i:i + 4]; i += 4
        elif wt == 2: n, i = varint(msg, i); v = msg[i:i + n]; i += n
        else: raise ValueError(wt)
        out.setdefault(f, []).append((wt, v))
    return out


def load_raw(path):
    """-> ({block origin: (N,3) uint32 voxel words}, voxel_size, voxels_per_side)"""
    b = open(path, 'rb').read(); i = 0
    count, i = varint(b, i); msgs = []
    for _ in range(count):
        n, i = varint(b, i); msgs.append(b[i:i + n]); i += n
    lay = fields(msgs[0])
    vs = struct.unpack('<d', lay[1][0][1])[0]; vps = lay[2][0][1]
    return load(path), vs, vps


def load(path):
    b = open(path, 'rb').read(); i = 0
    count, i = varint(b, i)
    msgs = []
    for _ in range(count):
        n, i = varint(b, i); msgs.append(b[i:i + n]); i += n
    blocks = {}
    for m in msgs[1:]:
        f = fields(m)
        d = lambda k: struct.unpack('<d', f[k][0][1])[0] if k in f else 0.0
        key = (round(d(3), 4), round(d(4), 4), round(d(5), 4))
        words = []
        for wt, v in f.get(7, []):
            if wt == 2:   # packed
                j = 0
                while j < len(v): x, j = varint(v, j); words.append(x)
            else: words.append(v)
        blocks[key] = np.array(words, dtype=np.uint32).reshape(-1, 3)
    return blocks


if __name__ == '__main__':
    a, b = load(sys.argv[1]), load(sys.argv[2])
    ka, kb = set(a), set(b)
    common = ka & kb
    print(f'blocks: A {len(ka)}  B {len(kb)}  common {len(common)}  only A {len(ka - kb)}  only B {len(kb - ka)}')
    tot = same = 0; dmax = wmax = 0.0; observed_a = observed_b = 0
    for k in common:
        va, vb = a[k], b[k]
        tot += len(va); same += int(np.all(va == vb, axis=1).sum())
        da, db = va[:, 0].view(np.float32), vb[:, 0].view(np.float32)
        wa, wb = va[:, 1].view(np.float32), vb[:, 1].view(np.float32)
        observed_a += int((wa > 0).sum()); observed_b += int((wb > 0).sum())
        m = (wa > 0) | (wb > 0)
        if m.any():
            dmax = max(dmax, float(np.nanmax(np.abs(da[m] - db[m])))); wmax = max(wmax, float(np.nanmax(np.abs(wa[m] - wb[m]))))
    print(f'voxels in common blocks: {tot}  bit-identical: {same} ({100.0 * same / max(tot, 1):.4f}%)')
    print(f'observed voxels (weight>0): A {observed_a}  B {observed_b}')
    print(f'max |distance diff| {dmax:.3g} m   max |weight diff| {wmax:.3g}')
