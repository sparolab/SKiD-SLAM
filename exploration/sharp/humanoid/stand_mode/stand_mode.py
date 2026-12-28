"""stand_mode.cpp for Python (MarsLab's humanoid.py, tests). Builds the library beside this file when it is missing or older than its sources."""
import ctypes
import os
import subprocess

import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
D = ctypes.POINTER(ctypes.c_double)
JOINTS = ('left_hip_yaw right_hip_yaw torso left_hip_roll right_hip_roll left_shoulder_pitch right_shoulder_pitch left_hip_pitch right_hip_pitch left_shoulder_roll '
          'right_shoulder_roll left_knee right_knee left_shoulder_yaw right_shoulder_yaw left_ankle right_ankle left_elbow right_elbow').split()      # the order of q, qd, target


def _library():
    out, src = os.path.join(HERE, 'libh1_stand.so'), [os.path.join(HERE, f) for f in ('stand_mode.cpp', 'stand_mode.h', 'h1_model.inc')]
    if not os.path.exists(out) or os.path.getmtime(out) < max(map(os.path.getmtime, src)):
        subprocess.run(['g++', '-std=c++17', '-O2', '-Wall', '-Wextra', '-shared', '-fPIC', '-o', out + '.new', src[0]], check=True)
        os.replace(out + '.new', out)
    lib = ctypes.CDLL(out)
    lib.h1_stand_new.restype, lib.h1_stand_new.argtypes = ctypes.c_void_p, [ctypes.c_double]
    lib.h1_stand_delete.argtypes = lib.h1_stand_reset.argtypes = [ctypes.c_void_p]
    lib.h1_stand_step.argtypes = [ctypes.c_void_p] + [ctypes.c_double] * 3 + [D] * 6
    lib.h1_stand_action.argtypes = [D] * 3
    lib.h1_stand_info.argtypes = [ctypes.c_void_p, D, ctypes.POINTER(ctypes.c_int)]
    return lib


class StandMode:
    """One per robot. step() returns (mode, target): mode 1: hold with target; 0: run the policy; 2: run the policy, its command handling started anew."""

    lib = None

    def __init__(self, gravity):
        StandMode.lib = StandMode.lib or _library()
        self.p, self.target = self.lib.h1_stand_new(gravity), np.zeros(19)

    def __del__(self):
        if getattr(self, 'p', None):
            self.lib.h1_stand_delete(self.p)

    def reset(self):
        self.lib.h1_stand_reset(self.p)

    def step(self, dt, v, w, quat_wxyz, gyro, q, qd, load):
        a = [np.ascontiguousarray(x, np.float64) for x in (quat_wxyz, gyro, q, qd, load)]
        mode = self.lib.h1_stand_step(self.p, dt, v, w, *(x.ctypes.data_as(D) for x in a), self.target.ctypes.data_as(D))
        return mode, self.target.copy()

    def info(self):
        """Seconds in the stand mode, ways out so far."""
        s, n = ctypes.c_double(), ctypes.c_int()
        self.lib.h1_stand_info(self.p, ctypes.byref(s), ctypes.byref(n))
        return s.value, n.value


def action(target, default):
    """What the policy sees as its last action after `target` was applied."""
    return np.clip((np.asarray(target) - default) / 0.5, -5, 5)
