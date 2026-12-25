#!/usr/bin/env python3
"""Isaac Lab checkpoint (rsl_rl .pt) -> the actor's weights for the MAREHumanoid plugin (MARE: scripts/setup_h1.sh):
  python3 export_policy.py CHECKPOINT.pt OUT.bin
Reads the .pt without PyTorch (a zip of a pickle and raw tensors). OUT.bin: 'H1PI', number of layers, then per layer
out, in (uint32), W (float32, row-major), b."""
import collections
import pickle
import struct
import sys
import zipfile

import numpy as np

DTYPES = {'FloatStorage': np.float32, 'DoubleStorage': np.float64, 'LongStorage': np.int64, 'IntStorage': np.int32}


def load(path):
    z = zipfile.ZipFile(path)
    pkl = next(n for n in z.namelist() if n.endswith('/data.pkl'))
    root = pkl[:-len('data.pkl')] + 'data/'

    def tensor(storage, offset, size, stride, *_):
        a = storage[offset:]
        return np.lib.stride_tricks.as_strided(a, size, [s * a.itemsize for s in stride]).copy()

    class Unpickler(pickle.Unpickler):
        def find_class(self, module, name):     # nothing else is allowed to run
            if name == '_rebuild_tensor_v2':
                return tensor
            if module == 'collections' and name == 'OrderedDict':
                return collections.OrderedDict
            if module == 'torch' and name in DTYPES:
                return name
            raise pickle.UnpicklingError('unexpected %s.%s in %s' % (module, name, path))

        def persistent_load(self, pid):         # ('storage', type, key, device, size)
            return np.frombuffer(z.read(root + pid[2]), DTYPES[pid[1]])

    return Unpickler(z.open(pkl)).load()


if __name__ == '__main__':
    sd = load(sys.argv[1])['model_state_dict']
    layers = sorted(int(k.split('.')[1]) for k in sd if k.startswith('actor.') and k.endswith('.weight'))
    shapes = [sd['actor.%d.weight' % k].shape for k in layers]
    if shapes[0][1] != 256 or shapes[-1][0] != 19:
        sys.exit('not the H1 rough-terrain policy: layers %s (want 256 inputs, 19 outputs)' % (shapes,))
    with open(sys.argv[2], 'wb') as f:
        f.write(b'H1PI' + struct.pack('<I', len(layers)))
        for k in layers:
            W, b = sd['actor.%d.weight' % k], sd['actor.%d.bias' % k]
            f.write(struct.pack('<II', *W.shape) + W.astype('<f4').tobytes() + b.astype('<f4').tobytes())
    print('%s: actor layers %s' % (sys.argv[2], shapes))
