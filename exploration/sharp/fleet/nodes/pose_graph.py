"""Pose graph of the whole team: all keyframes of all robots and the loops between them in one optimisation (numpy / scipy only).

Map fusion (core/) estimates one transform per pair of robots, which cannot straighten a robot's own path. This graph starts from
those transforms and moves the keyframes themselves. Poses are 4 x 4 matrices; a pose changes by T <- T exp(d), d = (rotation, translation).
Loops get a Huber kernel. The first keyframe of the first robot is fixed: everything is in that robot's frame."""
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu

HUBER = 1.345


def skew(v):
    o = np.zeros(v.shape[:-1] + (3, 3))
    o[..., 0, 1], o[..., 0, 2], o[..., 1, 2] = -v[..., 2], v[..., 1], -v[..., 0]
    o[..., 1, 0], o[..., 2, 0], o[..., 2, 1] = v[..., 2], -v[..., 1], v[..., 0]
    return o


def exp3(w):
    t = np.linalg.norm(w, axis=-1)[..., None, None]
    K, small = skew(w), t < 1e-6
    ts = np.where(small, 1.0, t)
    return np.eye(3) + np.where(small, 1.0, np.sin(ts) / ts) * K + np.where(small, 0.5, (1 - np.cos(ts)) / ts ** 2) * K @ K


def log3(R):
    c = np.clip((np.trace(R, axis1=-2, axis2=-1) - 1) / 2, -1, 1)
    t = np.arccos(c)
    v = np.stack([R[..., 2, 1] - R[..., 1, 2], R[..., 0, 2] - R[..., 2, 0], R[..., 1, 0] - R[..., 0, 1]], -1) / 2
    return v * np.where(t < 1e-6, 1.0, t / np.maximum(np.sin(t), 1e-9))[..., None]


def jr_inv(w):
    """Inverse right Jacobian of SO(3)."""
    t = np.linalg.norm(w, axis=-1)[..., None, None]
    K, small = skew(w), t < 1e-4
    ts = np.where(small, 1.0, t)
    return np.eye(3) + K / 2 + np.where(small, 1 / 12, 1 / ts ** 2 - (1 + np.cos(ts)) / (2 * ts * np.maximum(np.sin(ts), 1e-9))) * K @ K


def inv(T):
    R, o = np.swapaxes(T[..., :3, :3], -1, -2), np.zeros_like(T)
    o[..., :3, :3], o[..., :3, 3], o[..., 3, 3] = R, -(R @ T[..., :3, 3:4])[..., 0], 1
    return o


def linearise(X, I, J, Z):
    """Residuals (rotation, translation) of T_i^-1 T_j against Z and their Jacobians."""
    Ri, Rj, dt = X[I, :3, :3], X[J, :3, :3], X[J, :3, 3] - X[I, :3, 3]
    RiT, RzT = np.swapaxes(Ri, 1, 2), np.swapaxes(Z[:, :3, :3], 1, 2)
    Rij, tij = RiT @ Rj, (RiT @ dt[..., None])[..., 0]
    rr, rt = log3(RzT @ Rij), (RzT @ (tij - Z[:, :3, 3])[..., None])[..., 0]
    Ji, Jj, Q = np.zeros((len(I), 6, 6)), np.zeros((len(I), 6, 6)), jr_inv(rr)
    Ji[:, :3, :3], Jj[:, :3, :3] = -Q @ np.swapaxes(Rij, 1, 2), Q
    Ji[:, 3:, :3], Ji[:, 3:, 3:], Jj[:, 3:, 3:] = RzT @ skew(tij), -RzT, RzT @ Rij
    return np.concatenate([rr, rt], 1), Ji, Jj


def optimise(X, I, J, Z, S, robust, fixed=0, iterations=30, tol=1e-5):
    """X: (n, 4, 4) start; edges I -> J measure Z with sigmas S (m, 6: rad, m); robust: (m,) bool. -> poses, factorised
    information matrix (for covariance()), cost."""
    X, n, m, W = X.copy(), len(X), len(I), 1.0 / S
    free = np.array([k for k in range(n) if k != fixed])
    at = np.full(n, -1)
    at[free] = np.arange(len(free))
    lam, cost, lu = 1e-6, None, None

    def weighted(X):
        r, Ji, Jj = linearise(X, I, J, Z)
        r = r * W
        q = np.linalg.norm(r, axis=1)
        h = np.where(robust & (q > HUBER), HUBER / np.maximum(q, 1e-12), 1.0)
        return r, Ji, Jj, h, float(np.where(h < 1, HUBER * (q - HUBER / 2), q ** 2 / 2).sum())

    def system(Ji, Jj, h):
        s = np.sqrt(h)[:, None, None] * W[:, :, None]
        row = np.repeat(np.arange(6 * m).reshape(m, 6, 1), 6, 2)
        R, C, V = [], [], []
        for K, A in ((I, Ji * s), (J, Jj * s)):
            ok = at[K] >= 0
            R.append(row[ok].ravel())
            C.append((6 * at[K[ok], None, None] + np.arange(6)[None, None, :] + np.zeros((1, 6, 1), int)).ravel())
            V.append(A[ok].ravel())
        return coo_matrix((np.concatenate(V), (np.concatenate(R), np.concatenate(C))), (6 * m, 6 * len(free))).tocsc()

    r, Ji, Jj, h, cost = weighted(X)
    for _ in range(iterations):
        A = system(Ji, Jj, h)
        H, b = (A.T @ A).tocsc(), -(A.T @ (r * np.sqrt(h)[:, None]).ravel())
        D = H.diagonal()
        while True:
            H2 = H.copy()
            H2.setdiag(D * (1 + lam))
            d = splu(H2).solve(b).reshape(-1, 6)
            Y = X.copy()
            Y[free, :3, 3] += (X[free, :3, :3] @ d[:, 3:, None])[..., 0]
            Y[free, :3, :3] = X[free, :3, :3] @ exp3(d[:, :3])
            new = weighted(Y)
            if new[-1] <= cost or lam > 1e6:
                break
            lam *= 10
        done = cost - new[-1] < 1e-6 * max(cost, 1e-9) or abs(d).max() < tol
        X, (r, Ji, Jj, h, cost), lam = Y, new, max(lam / 10, 1e-9)
        if done:
            break
    A = system(Ji, Jj, h)
    return X, (splu((A.T @ A).tocsc()), at), cost


def covariance(info, k):
    """6 x 6 covariance (rotation, translation, in the pose's own axes) of pose k; zeros for the fixed one."""
    lu, at = info
    if at[k] < 0:
        return np.zeros((6, 6))
    e = np.zeros((lu.shape[0], 6))
    e[6 * at[k] + np.arange(6), np.arange(6)] = 1
    return lu.solve(e)[6 * at[k]:6 * at[k] + 6]
