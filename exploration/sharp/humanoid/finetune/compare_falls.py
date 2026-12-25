#!/usr/bin/env python3
"""Old against new policy on the same starts:  python3 compare_falls.py RESULT.json OLD NEW   (eval_falls.py, mj_falls.py)"""
import json
import math
import sys


def binom(k, n, p):
    return math.exp(math.lgamma(n + 1) - math.lgamma(k + 1) - math.lgamma(n - k + 1) + k * math.log(p) + (n - k) * math.log1p(-p))


def interval(k, n):
    def solve(f):
        lo, hi = 0.0, 1.0
        for _ in range(50):
            m = (lo + hi) / 2
            lo, hi = (m, hi) if f(m) else (lo, m)
        return lo
    return (0.0 if k == 0 else solve(lambda p: sum(binom(i, n, p) for i in range(k, n + 1)) < 0.025),
            1.0 if k == n else solve(lambda p: sum(binom(i, n, p) for i in range(k + 1)) > 0.025))


def main():
    R = json.load(open(sys.argv[1]))
    for g in sorted({r.get('gravity', 3.72) for r in R}):
        S = {n: {r['start']: r for r in R if r['policy'] == n and r.get('gravity', 3.72) == g} for n in sys.argv[2:4]}
        both = sorted(set(S[sys.argv[2]]) & set(S[sys.argv[3]]))
        F = {}
        for n, s in S.items():
            F[n] = {k for k in both if s[k]['fall']}
            up = [s[k] for k in both if not any(q[k]['fall'] for q in S.values())]     # starts that both survived
            mean = lambda q: sum(r[q] for r in up) / max(len(up), 1)
            lo, hi = interval(len(F[n]), len(both))
            print(f'g {g}: {n}: {len(F[n])} falls of {len(both)} = {100 * len(F[n]) / len(both):.1f} % (95 % {100 * lo:.1f}-{100 * hi:.1f}); '
                  f'speed {mean("speed"):.3f} (0.3), yaw rate {mean("yaw_rate"):.3f} (0.4), moved while turning {mean("turn_drift"):.2f} m')
        a, b = (F[n] for n in sys.argv[2:4])
        x, y = len(a - b), len(b - a)
        p = min(1.0, 2 * sum(binom(i, x + y, 0.5) for i in range(min(x, y) + 1))) if x + y else 1.0
        print(f'g {g}: only {sys.argv[2]} fell {x}, only {sys.argv[3]} fell {y}, McNemar p {p:.4f}')


if __name__ == '__main__':
    main()
