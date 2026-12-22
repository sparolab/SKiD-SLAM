"""hf_odom_fuser.py (SKID_R2_LIO_BACKEND=fastlio_hf): HF's world -> imu poses re-expressed in FAST-LIO's camera_init and
carried to the scan stamps. ROS-free part only (HfFuser).

    python3 -m pytest -p no:cacheprovider exploration/envs/common/ros1/skid_exploration/test/test_hf_odom_fuser.py
"""
import importlib.util
import os
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation as Rot

sys.dont_write_bytecode = True
_PATH = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'scripts', 'hf_odom_fuser.py')
_spec = importlib.util.spec_from_file_location('hf_odom_fuser', _PATH)
hf = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(hf)

NS = 1000000000


def ns(t):
    return int(round(t * NS))


def T_of(p, rpy):
    return hf.make_T(p, Rot.from_euler('xyz', rpy).as_quat())


def pq(T):
    return hf.split_T(T)


def true_pose(t):
    """A smooth ground-truth trajectory of the velodyne frame in a level world (walks, turns, rolls a little)."""
    return T_of([0.8 * t, 0.3 * np.sin(0.5 * t), 0.02 * t], [0.05 * np.sin(t), 0.03 * np.cos(0.7 * t), 0.2 * t])


# camera_init = the first IMU frame: tilted with respect to the level world by the start attitude
T_WORLD_C = true_pose(0.0)
# HF world: gravity aligned, zero yaw/position of hf_base at its start (a different fixed frame from camera_init)
T_HFW_WORLD = T_of([-0.25, 0.0, -0.45], [0.0, 0.0, 0.0]) @ hf.inv_T(T_of([0, 0, 0], [0, 0, 0]))


def fastlio(t, drift=None):
    """FAST-LIO camera_init -> body, optionally with a drift applied in camera_init."""
    T = hf.inv_T(T_WORLD_C) @ true_pose(t)
    return (drift(t) @ T) if drift is not None else T


def hf_world_imu(t):
    return T_HFW_WORLD @ true_pose(t)


def close(T1, T2, pos=1e-6, rot=1e-6):
    d = hf.inv_T(T1) @ T2
    return np.linalg.norm(d[:3, 3]) < pos and hf.rot_angle(d[:3, :3]) < rot


def test_make_split_inverse_round_trip():
    T = T_of([1, -2, 3], [0.1, -0.2, 0.3])
    p, q = pq(T)
    assert close(hf.make_T(p, q), T)
    assert close(T @ hf.inv_T(T), np.eye(4))


def test_fastlio_passes_through_before_the_first_hf_state():
    f = hf.HfFuser()
    for k in range(5):
        t = 0.1 * k
        out = f.add_fastlio(ns(t), *pq(fastlio(t)))
        assert out[0] == ns(t)
        assert close(hf.make_T(out[1], out[2]), fastlio(t))
    assert f.A is None and f.hf_used == 0


def test_stamps_are_the_scan_stamps_exactly():
    f = hf.HfFuser()
    stamps = [1234567891, 1334567891, 1434567893]
    for s in stamps:
        f.add_hf(s - 7000000, *pq(hf_world_imu(s * 1e-9)))
        out = f.add_fastlio(s, *pq(fastlio(s * 1e-9)))
        assert out[0] == s


def test_no_jump_at_the_anchor_and_exact_when_fastlio_has_no_drift():
    """Without FAST-LIO drift HF and FAST-LIO agree up to the fixed frame change; the output equals FAST-LIO."""
    f = hf.HfFuser()
    f.add_fastlio(ns(0.0), *pq(fastlio(0.0)))
    for k in range(1, 60):
        t_s = 0.1 * k
        f.add_hf(ns(t_s - 0.04), *pq(hf_world_imu(t_s - 0.04)))   # HF state 40 ms before the scan
        out = f.add_fastlio(ns(t_s), *pq(fastlio(t_s)))
        assert close(hf.make_T(out[1], out[2]), fastlio(t_s), 1e-3, 1e-4)
    assert f.jumps == 0 and f.hf_used > 50
    # the anchor A maps HF's world into camera_init
    assert close(f.A, hf.inv_T(T_WORLD_C) @ hf.inv_T(T_HFW_WORLD), 1e-3, 1e-4)


def test_output_follows_hf_when_fastlio_drifts():
    """FAST-LIO drifts in camera_init (yaw and position growing with time); HF is drift-free: the output is HF's pose in
    camera_init at each scan stamp, up to FAST-LIO's relative motion over the HF -> scan lag."""
    def drift(t):
        return T_of([0.02 * t, -0.01 * t, 0.005 * t], [0.0, 0.0, 0.004 * t])
    f = hf.HfFuser()
    f.add_fastlio(ns(0.0), *pq(fastlio(0.0, drift)))
    errs_fl, errs_out = [], []
    for k in range(1, 300):
        t_s = 0.1 * k
        f.add_hf(ns(t_s - 0.04), *pq(hf_world_imu(t_s - 0.04)))
        out = f.add_fastlio(ns(t_s), *pq(fastlio(t_s, drift)))
        truth = fastlio(t_s)
        errs_fl.append(np.linalg.norm(fastlio(t_s, drift)[:3, 3] - truth[:3, 3]))
        errs_out.append(np.linalg.norm(hf.make_T(out[1], out[2])[:3, 3] - truth[:3, 3]))
    assert max(errs_fl) > 0.5           # FAST-LIO drifted by more than half a metre
    assert max(errs_out) < 0.01         # the output stays on HF (only the 40 ms carry-over of the drift rate)


def test_hf_state_newer_than_fastlio_waits_for_the_next_scan():
    f = hf.HfFuser()
    f.add_fastlio(ns(0.0), *pq(fastlio(0.0)))
    f.add_hf(ns(0.05), *pq(hf_world_imu(0.05)))
    assert f.hf_used == 0 and len(f.pending) == 1
    f.add_fastlio(ns(0.1), *pq(fastlio(0.1)))
    assert f.hf_used == 1 and not f.pending and f.corr_stamp_ns == ns(0.05)


def test_interpolation_between_fastlio_poses():
    f = hf.HfFuser()
    f.add_fastlio(ns(1.0), *pq(fastlio(1.0)))
    f.add_fastlio(ns(1.1), *pq(fastlio(1.1)))
    T = f.fastlio_at(ns(1.05))
    assert close(T, fastlio(1.05), 2e-3, 2e-3)
    assert f.fastlio_at(ns(0.9)) is None and f.fastlio_at(ns(1.2)) is None


def test_hf_older_than_history_is_dropped_and_older_than_current_is_ignored():
    f = hf.HfFuser(history_s=1.0)
    for k in range(30):
        f.add_fastlio(ns(0.1 * k), *pq(fastlio(0.1 * k)))
    f.add_hf(ns(0.5), *pq(hf_world_imu(0.5)))       # before the 1 s history
    assert f.hf_dropped_old == 1 and f.A is None
    f.add_hf(ns(2.85), *pq(hf_world_imu(2.85)))
    assert f.hf_used == 1
    f.add_hf(ns(2.80), *pq(hf_world_imu(2.80)))     # older than the state in use
    assert f.hf_used == 1


def test_bad_input_is_dropped():
    f = hf.HfFuser()
    assert f.add_fastlio(ns(1.0), [np.nan, 0, 0], [0, 0, 0, 1]) is None
    assert f.add_fastlio(ns(1.0), [0, 0, 0], [0, 0, 0, 2]) is None
    assert f.add_fastlio(ns(1.0), [0, 0, 0], [0, 0, 0, 1]) is not None
    assert f.add_fastlio(ns(1.0), [0, 0, 0], [0, 0, 0, 1]) is None      # stamp not increasing
    assert f.fl_dropped == 3
    f.add_hf(ns(1.0), [0, np.inf, 0], [0, 0, 0, 1])
    assert f.hf_dropped_bad == 1


def test_stale_hf_holds_the_last_correction():
    def drift(t):
        return T_of([0.05 * t, 0, 0], [0, 0, 0])
    f = hf.HfFuser()
    f.add_fastlio(ns(0.0), *pq(fastlio(0.0, drift)))
    for k in range(1, 50):
        f.add_hf(ns(0.1 * k - 0.04), *pq(hf_world_imu(0.1 * k - 0.04)))
        f.add_fastlio(ns(0.1 * k), *pq(fastlio(0.1 * k, drift)))
    corr = f.corr.copy()
    for k in range(50, 80):   # HF silent for 3 s
        out = f.add_fastlio(ns(0.1 * k), *pq(fastlio(0.1 * k, drift)))
        assert close(hf.make_T(out[1], out[2]), corr @ fastlio(0.1 * k, drift))
    assert f.hf_age_s(ns(7.9)) == pytest.approx(7.9 - 4.86, abs=1e-6)


def test_a_reset_of_hf_counts_as_a_jump():
    f = hf.HfFuser(jump_m=0.5)
    f.add_fastlio(ns(0.0), *pq(fastlio(0.0)))
    for k in range(1, 10):
        f.add_hf(ns(0.1 * k - 0.04), *pq(hf_world_imu(0.1 * k - 0.04)))
        f.add_fastlio(ns(0.1 * k), *pq(fastlio(0.1 * k)))
    f.add_hf(ns(0.96), *pq(T_of([2.0, 0, 0], [0, 0, 0]) @ hf_world_imu(0.96)))
    f.add_fastlio(ns(1.0), *pq(fastlio(1.0)))
    assert f.jumps == 1


def _run_with_preinit(f, gate_at):
    """HF publishes states at the base->imu offset before it is initialised (cand12: a 2.3 m anchor offset), then real
    states from gate_at on. Returns the worst output error against FAST-LIO (no FAST-LIO drift)."""
    bad = T_of([0.25, 0.0, 0.45], [0.0, 0.0, 0.0])
    f.add_fastlio(ns(0.0), *pq(fastlio(0.0)))
    worst = 0.0
    for k in range(1, 80):
        t_s = 0.1 * k
        if t_s < gate_at:
            f.add_hf(ns(t_s - 0.04), *pq(bad))
        else:
            if f.ready_ns is None:
                f.set_ready(ns(t_s - 0.04))
            f.add_hf(ns(t_s - 0.04), *pq(hf_world_imu(t_s - 0.04)))
        out = f.add_fastlio(ns(t_s), *pq(fastlio(t_s)))
        d = hf.inv_T(hf.make_T(out[1], out[2])) @ fastlio(t_s)
        worst = max(worst, float(np.linalg.norm(d[:3, 3])))
    return worst


def test_init_gate_ignores_preinit_states_so_the_anchor_is_right():
    """SKID_HF_INIT_GATE=on: states before HF's first smoother state are ignored; the anchor and output are exact."""
    f = hf.HfFuser(require_init=True)
    assert _run_with_preinit(f, gate_at=3.0) < 1e-3
    assert f.hf_before_init > 20 and f.hf_used > 40
    assert close(f.A, hf.inv_T(T_WORLD_C) @ hf.inv_T(T_HFW_WORLD), 1e-3, 1e-4)


def test_without_the_gate_a_preinit_anchor_offsets_the_output():
    """Old behaviour (gate off): the anchor is taken from a pre-initialisation state and the output is offset."""
    f = hf.HfFuser()
    assert _run_with_preinit(f, gate_at=3.0) > 0.3
    assert f.hf_before_init == 0 and f.jumps >= 1


def _run_with_restart(f, gated, drift=None):
    """HF runs 0-4 s, crashes (no states 4-8 s), is respawned and comes back in a NEW world frame W' (8 s on), first
    with pre-initialisation states at the base->imu offset (8-9 s), then real states. Returns the worst output error
    against the drift-free truth and the largest step between consecutive outputs beyond FAST-LIO's own step."""
    T_HFW2 = T_of([3.0, -1.0, 0.2], [0.0, 0.0, 1.1]) @ T_HFW_WORLD   # the respawned HF's world
    bad = T_of([0.25, 0.0, 0.45], [0.0, 0.0, 0.0])
    truth = lambda t: hf.inv_T(T_WORLD_C) @ true_pose(t)
    f.add_fastlio(ns(0.0), *pq(fastlio(0.0, drift)))
    worst, step, prev = 0.0, 0.0, None
    for k in range(1, 160):
        t_s, t_h = 0.1 * k, 0.1 * k - 0.04
        if t_h < 4.0 or t_h >= 9.0:
            W = T_HFW_WORLD if t_h < 4.0 else T_HFW2
            if gated and f.ready_ns is None:
                f.set_ready(ns(t_h))
            f.add_hf(ns(t_h), *pq(W @ true_pose(t_h)))
        elif t_h >= 8.0:
            f.add_hf(ns(t_h), *pq(bad))
        out = f.add_fastlio(ns(t_s), *pq(fastlio(t_s, drift)))
        T = hf.make_T(out[1], out[2])
        worst = max(worst, float(np.linalg.norm((hf.inv_T(T) @ truth(t_s))[:3, 3])))
        if prev is not None:
            own = hf.inv_T(fastlio(t_s - 0.1, drift)) @ fastlio(t_s, drift)
            step = max(step, float(np.linalg.norm((hf.inv_T(prev @ own) @ T)[:3, 3])))
        prev = T
    return worst, step


def test_respawn_reanchors_the_new_hf_world_without_a_jump():
    """SKID_HF_RESPAWN=on (restart_gap_s > 0) with the init gate: the restart is detected, pre-init states of the new
    HF are ignored, and A is re-anchored so the output neither jumps nor leaves the truth."""
    f = hf.HfFuser(require_init=True, restart_gap_s=3.0)
    worst, step = _run_with_restart(f, gated=True)
    assert f.restarts == 1 and f.jumps == 0
    assert worst < 1e-3 and step < 1e-3


def test_respawn_keeps_the_drift_correction_across_the_restart():
    """With FAST-LIO drifting, HF's correction is held over the outage and continues from it after the restart."""
    drift = lambda t: T_of([0.05 * t, 0.0, 0.0], [0.0, 0.0, 0.0])
    f = hf.HfFuser(require_init=True, restart_gap_s=3.0)
    worst, step = _run_with_restart(f, gated=True, drift=drift)
    assert f.restarts == 1 and f.jumps == 0
    # the outage (4-9 s) adds FAST-LIO's drift over ~5 s (0.25 m); no step at the restart
    assert worst < 0.3 and step < 0.06


def test_without_respawn_a_new_hf_world_jumps():
    """Old behaviour (restart_gap_s = 0): the new HF world is taken in the old anchor, so the output jumps."""
    f = hf.HfFuser(require_init=True)
    worst, step = _run_with_restart(f, gated=True)
    assert f.restarts == 0 and f.jumps >= 1 and worst > 1.0


# ---- SKID_HF_ANCHOR_SETTLE_S: anchor only once HF has settled ---------------------------------------------------------
def hf_converging(t, t0, tilt_deg=3.0, yaw_deg=12.0, tau=1.5):
    """HF's world -> imu while it converges after its start at t0: an attitude error (tilt and yaw) and a position
    error that decay with time constant tau; exact afterwards."""
    k = np.exp(-(t - t0) / tau)
    err = T_of([0.3 * k, -0.2 * k, 0.1 * k], [np.radians(tilt_deg) * k, 0.0, np.radians(yaw_deg) * k])
    return T_HFW_WORLD @ true_pose(t) @ err


def _run_converging(f, t0=2.0, t_end=25.0):
    """FAST-LIO without drift; HF starts at t0 with a 3 deg tilt / 12 deg yaw transient. Returns the worst rotation
    (rad) and position (m) error of the output against the truth, and the largest step beyond FAST-LIO's own."""
    f.add_fastlio(ns(0.0), *pq(fastlio(0.0)))
    rot = pos = step = 0.0
    prev = None
    for k in range(1, int(t_end * 10)):
        t_s, t_h = 0.1 * k, 0.1 * k - 0.04
        if t_h >= t0:
            f.add_hf(ns(t_h), *pq(hf_converging(t_h, t0)))
        out = f.add_fastlio(ns(t_s), *pq(fastlio(t_s)))
        T = hf.make_T(out[1], out[2])
        d = hf.inv_T(T) @ fastlio(t_s)
        rot, pos = max(rot, hf.rot_angle(d[:3, :3])), max(pos, float(np.linalg.norm(d[:3, 3])))
        if prev is not None:
            own = hf.inv_T(fastlio(t_s - 0.1)) @ fastlio(t_s)
            step = max(step, float(np.linalg.norm((hf.inv_T(prev @ own) @ T)[:3, 3])))
        prev = T
    return rot, pos, step


def test_single_sample_anchor_freezes_hfs_start_transient_into_the_output():
    """Switch off (the behaviour of the runs up to 4nZ5N3): the first HF state is the anchor, so HF's start error
    (3 deg tilt, 12 deg yaw) ends up in the output once HF has converged."""
    f = hf.HfFuser()
    rot, pos, _ = _run_converging(f)
    assert rot > np.radians(10.0) and pos > 0.2


def test_settled_anchor_keeps_hfs_start_transient_out_of_the_output():
    f = hf.HfFuser(settle_s=3.0)
    rot, pos, step = _run_converging(f)
    assert f.A is not None and f.settle_timeouts == 0 and f.jumps == 0
    assert f.hf_settling > 50                                  # the transient was waited out
    # the anchor's rotation is within the settle tolerance (0.29 deg); 25 s x 0.8 m/s from the origin that is < 0.1 m
    assert rot < np.radians(0.3) and pos < 0.1 and step < 0.05   # and no jump at the anchor
    assert close(f.A, hf.inv_T(T_WORLD_C) @ hf.inv_T(T_HFW_WORLD), 0.05, np.radians(0.3))
    assert f.settle_spread[0] <= f.settle_rad and f.settle_spread[1] <= f.settle_m


def test_settled_anchor_still_follows_hf_when_fastlio_drifts_afterwards():
    drift = lambda t: T_of([0.02 * max(0.0, t - 12.0), 0.0, 0.0], [0.0, 0.0, 0.0])   # FAST-LIO drifts from 12 s on
    f = hf.HfFuser(settle_s=3.0)
    f.add_fastlio(ns(0.0), *pq(fastlio(0.0, drift)))
    worst = 0.0
    for k in range(1, 400):
        t_s, t_h = 0.1 * k, 0.1 * k - 0.04
        if t_h >= 2.0:
            f.add_hf(ns(t_h), *pq(hf_converging(t_h, 2.0)))
        out = f.add_fastlio(ns(t_s), *pq(fastlio(t_s, drift)))
        if t_s > 12.0:
            worst = max(worst, float(np.linalg.norm(hf.make_T(out[1], out[2])[:3, 3] - fastlio(t_s)[:3, 3])))
    assert f.A is not None and f.hf_used > 200
    assert worst < 0.15                                         # FAST-LIO alone would be 0.56 m off at 40 s


def test_settle_timeout_takes_the_newest_window_and_counts_it():
    """HF that never agrees with FAST-LIO within the tolerance: anchored at settle_max_s from the newest window."""
    f = hf.HfFuser(settle_s=2.0, settle_max_s=6.0)
    f.add_fastlio(ns(0.0), *pq(fastlio(0.0)))
    wobble = lambda t: T_of([0.0, 0.0, 0.0], [0.03 * np.sin(3.0 * t), 0.0, 0.0])   # 1.7 deg, does not decay
    anchored = None
    for k in range(1, 120):
        t_s, t_h = 0.1 * k, 0.1 * k - 0.04
        f.add_hf(ns(t_h), *pq(T_HFW_WORLD @ true_pose(t_h) @ wobble(t_h)))
        f.add_fastlio(ns(t_s), *pq(fastlio(t_s)))
        if anchored is None and f.A is not None:
            anchored = t_s
    assert anchored is not None and 5.9 < anchored < 6.4
    assert f.settle_timeouts == 1 and f.settle_spread[0] > f.settle_rad


def test_restart_reanchor_waits_for_the_new_hf_to_settle_and_stays_continuous():
    """After an HF restart the new world W' is re-anchored from a settled window too: the held correction continues,
    and the respawned HF's start transient does not reach the output."""
    T_HFW2 = T_of([3.0, -1.0, 0.2], [0.0, 0.0, 1.1]) @ T_HFW_WORLD
    drift = lambda t: T_of([0.005 * t, 0.0, 0.0], [0.0, 0.0, 0.0])   # 1.5 cm over a window: within settle_m
    f = hf.HfFuser(require_init=True, restart_gap_s=3.0, settle_s=3.0)
    f.add_fastlio(ns(0.0), *pq(fastlio(0.0, drift)))
    rot = step = 0.0
    prev = None
    for k in range(1, 300):
        t_s, t_h = 0.1 * k, 0.1 * k - 0.04
        if t_h < 10.0:
            if f.ready_ns is None:
                f.set_ready(ns(t_h))
            f.add_hf(ns(t_h), *pq(T_HFW_WORLD @ true_pose(t_h)))
        elif t_h >= 15.0:
            if f.ready_ns is None:
                f.set_ready(ns(t_h))
            k2 = np.exp(-(t_h - 15.0) / 1.5)
            err = T_of([0.3 * k2, 0, 0], [np.radians(3.0) * k2, 0.0, np.radians(12.0) * k2])
            f.add_hf(ns(t_h), *pq(T_HFW2 @ true_pose(t_h) @ err))
        out = f.add_fastlio(ns(t_s), *pq(fastlio(t_s, drift)))
        T = hf.make_T(out[1], out[2])
        rot = max(rot, hf.rot_angle((hf.inv_T(T) @ fastlio(t_s))[:3, :3]))
        if prev is not None:
            own = hf.inv_T(fastlio(t_s - 0.1, drift)) @ fastlio(t_s, drift)
            step = max(step, float(np.linalg.norm((hf.inv_T(prev @ own) @ T)[:3, 3])))
        prev = T
    assert f.restarts == 1 and f.settle_timeouts == 0
    assert rot < np.radians(0.3) and step < 0.06


def test_settle_off_is_the_old_fuser():
    a, b = hf.HfFuser(), hf.HfFuser(settle_s=0.0)
    assert _run_converging(a) == _run_converging(b)


def test_settle_needs_fastlio_and_hf_to_agree_a_fast_drift_ends_in_the_timeout():
    """The limit of the rule: FAST-LIO drifting 5 cm/s against HF never agrees within settle_m over 3 s, so the
    anchor is taken at settle_max_s and counted."""
    drift = lambda t: T_of([0.05 * t, 0.0, 0.0], [0.0, 0.0, 0.0])
    f = hf.HfFuser(settle_s=3.0, settle_max_s=8.0)
    f.add_fastlio(ns(0.0), *pq(fastlio(0.0, drift)))
    for k in range(1, 120):
        f.add_hf(ns(0.1 * k - 0.04), *pq(hf_world_imu(0.1 * k - 0.04)))
        f.add_fastlio(ns(0.1 * k), *pq(fastlio(0.1 * k, drift)))
    assert f.A is not None and f.settle_timeouts == 1


# ---- SKID_HF_ANCHOR_LEVEL: roll/pitch of the anchor from gravity, yaw + position from the window ---------------------
GRAVITY_C = hf.inv_T(T_WORLD_C)[:3, :3] @ np.array([0.0, 0.0, -9.81])   # gravity in camera_init (not level)
FL_TILT = lambda t: T_of([0.0, 0.0, 0.0], [np.radians(1.5), np.radians(-1.0), 0.0])   # FAST-LIO's frame is tilted


def _run_level(f, gravity_at=0.0, t_end=20.0):
    """HF exact in its gravity-aligned world; FAST-LIO carries a constant 1.8 deg tilt. Returns the worst output
    rotation error (rad) after the anchor, and the largest position step beyond FAST-LIO's own."""
    f.add_fastlio(ns(0.0), *pq(fastlio(0.0, FL_TILT)))
    rot = step = 0.0
    prev = None
    for k in range(1, int(t_end * 10)):
        t_s, t_h = 0.1 * k, 0.1 * k - 0.04
        if t_s >= gravity_at:
            f.set_gravity(GRAVITY_C)
        if t_h >= 2.0:
            f.add_hf(ns(t_h), *pq(hf_world_imu(t_h)))
        out = f.add_fastlio(ns(t_s), *pq(fastlio(t_s, FL_TILT)))
        T = hf.make_T(out[1], out[2])
        if f.A is not None:
            rot = max(rot, hf.rot_angle((hf.inv_T(T) @ fastlio(t_s))[:3, :3]))
        if prev is not None:
            own = hf.inv_T(fastlio(t_s - 0.1, FL_TILT)) @ fastlio(t_s, FL_TILT)
            step = max(step, float(np.linalg.norm((hf.inv_T(prev @ own) @ T)[:3, 3])))
        prev = T
    return rot, step


def test_level_T_keeps_yaw_and_the_pivot_and_sets_up():
    A = T_of([1.0, -2.0, 0.5], [0.04, -0.03, 0.7])
    up = np.array([0.01, -0.02, 1.0]); up /= np.linalg.norm(up)
    pivot = np.array([3.0, 1.0, 0.2])
    L = hf.level_T(A, up, pivot)
    assert np.allclose(L[:3, 2], up, atol=1e-9)                       # W's up maps onto up in C
    assert np.allclose(L[:3, :3] @ pivot + L[:3, 3], A[:3, :3] @ pivot + A[:3, 3], atol=1e-9)
    assert hf.rot_angle(A[:3, :3].T @ L[:3, :3]) < 0.06               # only the small tilt changed
    assert abs(np.arctan2(L[1, 0], L[0, 0]) - np.arctan2(A[1, 0], A[0, 0])) < 2e-3   # yaw kept


def test_window_anchor_alone_takes_fastlios_tilt():
    """6-DoF window: the output attitude is tied to FAST-LIO's (tilted) frame."""
    f = hf.HfFuser(settle_s=3.0)
    rot, _ = _run_level(f)
    assert f.A is not None and rot > np.radians(1.5)


def test_levelled_anchor_gives_hfs_gravity_and_no_position_step():
    f = hf.HfFuser(settle_s=3.0, level=True)
    rot, step = _run_level(f)
    assert f.A is not None and f.settle_timeouts == 0 and f.level_waits == 0
    assert rot < np.radians(0.1)                                      # the 1.8 deg FAST-LIO tilt is gone
    assert step < 0.02                                                # the position does not step at the anchor
    assert np.radians(1.5) < f.level_rad < np.radians(2.1)


def test_levelled_anchor_waits_for_gravity():
    f = hf.HfFuser(settle_s=3.0, level=True)
    f.add_fastlio(ns(0.0), *pq(fastlio(0.0, FL_TILT)))
    anchored = None
    for k in range(1, 150):
        t_s, t_h = 0.1 * k, 0.1 * k - 0.04
        if t_s >= 9.0:
            f.set_gravity(GRAVITY_C)
        f.add_hf(ns(t_h), *pq(hf_world_imu(t_h)))
        out = f.add_fastlio(ns(t_s), *pq(fastlio(t_s, FL_TILT)))
        if f.A is None:
            assert close(hf.make_T(out[1], out[2]), fastlio(t_s, FL_TILT))   # FAST-LIO passes through meanwhile
        elif anchored is None:
            anchored = t_s
    assert anchored is not None and 9.0 <= anchored < 9.3 and f.level_waits > 30


def test_levelled_anchor_with_hfs_start_transient():
    """Both together: HF's 3 deg / 12 deg start transient is waited out, then the anchor is levelled."""
    f = hf.HfFuser(settle_s=3.0, level=True)
    f.set_gravity(GRAVITY_C)
    rot, pos, step = _run_converging(f)
    assert f.A is not None and f.settle_timeouts == 0
    assert rot < np.radians(0.3) and step < 0.05


def test_level_off_and_bad_gravity_change_nothing():
    a, b = hf.HfFuser(settle_s=3.0), hf.HfFuser(settle_s=3.0, level=False)
    b.set_gravity(GRAVITY_C)
    assert _run_converging(a) == _run_converging(b)
    c = hf.HfFuser(settle_s=3.0, level=True)
    c.set_gravity([np.nan, 0.0, 0.0]); c.set_gravity([0.0, 0.0, 0.0])
    assert c.up_c is None



# ---- SKID_HF_FALLBACK: a dead HF is not respawned; FAST-LIO continues from the last fused pose ----------------------
def test_fallback_continues_from_the_last_fused_pose_without_a_step():
    """HF dies at 4 s. From 3 s after its last state the correction is frozen: the output keeps FAST-LIO's motion from
    the last fused pose (no step in position or attitude, yaw kept), and states of a later HF (a new world) are
    ignored instead of re-anchored."""
    drift = lambda t: T_of([0.05 * t, 0.0, 0.0], [0.0, 0.0, 0.002 * t])
    f = hf.HfFuser(require_init=True, fallback_gap_s=3.0)
    T_HFW2 = T_of([3.0, -1.0, 0.2], [0.0, 0.0, 1.1]) @ T_HFW_WORLD
    f.add_fastlio(ns(0.0), *pq(fastlio(0.0, drift)))
    step_m = step_rad = 0.0
    prev = corr_at_death = None
    for k in range(1, 200):
        t_s, t_h = 0.1 * k, 0.1 * k - 0.04
        if t_h < 4.0 or t_h >= 9.0:
            if f.ready_ns is None:
                f.set_ready(ns(t_h))
            f.add_hf(ns(t_h), *pq((T_HFW_WORLD if t_h < 4.0 else T_HFW2) @ true_pose(t_h)))
        out = f.add_fastlio(ns(t_s), *pq(fastlio(t_s, drift)))
        T = hf.make_T(out[1], out[2])
        if prev is not None:
            own = hf.inv_T(fastlio(t_s - 0.1, drift)) @ fastlio(t_s, drift)
            d = hf.inv_T(prev @ own) @ T
            step_m, step_rad = max(step_m, float(np.linalg.norm(d[:3, 3]))), max(step_rad, hf.rot_angle(d[:3, :3]))
        prev = T
        if abs(t_s - 5.0) < 1e-9:
            corr_at_death = f.corr.copy()
    assert f.fallback_ns is not None and 6.9 < f.fallback_ns / NS < 7.2
    assert f.restarts == 0 and f.jumps == 0 and f.hf_after_fallback > 50
    assert np.allclose(f.corr, corr_at_death)          # frozen for the rest of the run
    assert step_m < 0.06 and step_rad < 0.01


def test_fallback_is_off_by_default_and_not_taken_before_the_first_anchor():
    f = hf.HfFuser(require_init=True)
    _run_with_restart(f, gated=True)
    assert f.fallback_ns is None
    g = hf.HfFuser(require_init=True, fallback_gap_s=3.0)     # HF never came up: plain FAST-LIO, no fallback event
    for k in range(100):
        out = g.add_fastlio(ns(0.1 * k), *pq(fastlio(0.1 * k)))
        assert np.allclose(hf.make_T(out[1], out[2]), fastlio(0.1 * k))
    assert g.fallback_ns is None
