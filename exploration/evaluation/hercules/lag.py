"""How late does the simulated drone follow its command? One first-order lag and one delay for all brakings of a run together, least squares on the
velocity. A window is 1 s before the path's speed begins to fall from at least 0.4 m/s until 2.5 s after it, when it falls to at most 0.1 m/s."""
import numpy as np

LAGS, DELAYS = np.arange(.20, 1.51, .05), np.arange(0, .41, .02)
STEP = .02     # s


def windows(t, speed):
    out, fast = [], None
    for i, v in enumerate(speed):
        if v >= .4:
            fast = i
        elif v <= .1 and fast is not None:
            out.append((t[fast] - 1, t[fast] + 2.5))
            fast = None
    return out


def _squares(command, velocity, lag, late):
    """sum of the squared errors of one window"""
    k = int(round(late / STEP))
    c = np.vstack([np.repeat(command[:1], k, 0), command[:len(command) - k]]) if k else command
    a, x, s = 1 - np.exp(-STEP / lag), velocity[0].copy(), 0
    for n in range(1, len(c)):
        x = x + (c[n] - x) * a
        d = x - velocity[n]
        s += d @ d
    return s


def fit(brakings, draws=200):
    """brakings: [(command n x 3, velocity n x 3)] at 50 Hz -> (lag, delay, remaining error m/s), and the 90 % ranges of lag, delay and their sum"""
    E = np.array([[[_squares(c, v, lag, late) for late in DELAYS] for lag in LAGS] for c, v in brakings])
    n = np.array([len(c) for c, _ in brakings])

    def best(which):
        m = E[which].sum(0)
        i, j = np.unravel_index(m.argmin(), m.shape)
        return LAGS[i], DELAYS[j], np.sqrt(m[i, j] / n[which].sum())
    rng = np.random.default_rng(0)
    B = np.array([best(rng.integers(0, len(n), len(n)))[:2] for _ in range(draws)])
    return best(np.arange(len(n))), np.percentile(B[:, 0], [5, 95]), np.percentile(B[:, 1], [5, 95]), np.percentile(B.sum(1), [5, 95])
