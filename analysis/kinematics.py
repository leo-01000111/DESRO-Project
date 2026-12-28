"""Kinematic model of the parallel Schönflies motion generator.

Base frame: origin on the robot's centre line, at the height of the motor axes, z up.
Leg i lies in the vertical plane at angle alpha_i from the x axis, counterclockwise from above.
Platform pose X = (x, y, z, phi): pinion centre and tool angle, counterclockwise from above.
Half A (legs 1, 2) is on the +y side, half B (legs 3, 4) on the -y side; both slide along x.
Units: mm and rad.
"""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Params:
    R: float   # distance from the centre line to each motor axis
    L1: float  # arm length, motor to elbow
    L2: float  # forearm length, elbow to platform
    a: float   # attachment points: half the spacing along x
    b: float   # attachment points: offset from the pinion centre along y
    r: float   # pinion radius
    alpha: tuple[float, ...] = tuple(np.radians([45, 135, 225, 315]))  # leg angles


def elbows(q, p):
    """Elbow positions E_i, one row per leg. q_i is the arm angle below horizontal."""
    q = np.asarray(q, dtype=float)
    alpha = np.asarray(p.alpha)
    rho = p.R + p.L1 * np.cos(q)  # distance from the centre line
    return np.column_stack([rho * np.cos(alpha), rho * np.sin(alpha), -p.L1 * np.sin(q)])


def attachments(X, p):
    """Platform attachment points P_i, one row per leg, for the pose X = (x, y, z, phi)."""
    x, y, z, phi = X
    dA = -p.r * phi  # slide of half A along x
    dB = +p.r * phi  # slide of half B along x
    return np.array([
        [x + p.a + dA, y + p.b, z],
        [x - p.a + dA, y + p.b, z],
        [x - p.a + dB, y - p.b, z],
        [x + p.a + dB, y - p.b, z],
    ])


def constraints(X, q, p):
    """c_i = f_i . f_i - L2^2, with f_i = P_i - E_i the forearm vector. All zero when closed."""
    f = attachments(X, p) - elbows(q, p)
    return np.sum(f * f, axis=1) - p.L2**2


def ik(X, p, elbow_out=True):
    """Motor angles q for the pose X. A leg that cannot reach its attachment point gives nan.

    Each leg gives A cos q + B sin q = C, i.e. M cos(q - psi) = C, with two solutions.
    With the platform below the motors, "+" puts the elbow outwards and "-" inwards.
    """
    px, py, pz = attachments(X, p).T
    alpha = np.asarray(p.alpha)
    # attachment point in the frame of the motor, along rho, u and z
    d = px * np.cos(alpha) + py * np.sin(alpha) - p.R
    t = py * np.cos(alpha) - px * np.sin(alpha)
    h = pz

    A = -2 * d * p.L1
    B = 2 * h * p.L1
    C = p.L2**2 - d**2 - t**2 - h**2 - p.L1**2
    M = np.hypot(A, B)
    psi = np.arctan2(B, A)

    q = np.full(len(alpha), np.nan)
    ok = (M > 0) & (np.abs(C) <= M)
    sign = 1 if elbow_out else -1
    q[ok] = psi[ok] + sign * np.arccos(C[ok] / M[ok])
    return q


def jacobians(X, q, p):
    """Matrices A and B of the velocity model A Xdot = B qdot, at a closed pose (X, q).

    Row i states that both ends of forearm i have the same speed along it: f_i . pdot_i = f_i . edot_i.
    Xdot = (xdot, ydot, zdot, phidot). A is in mm, except its last column in mm^2. B is diagonal, in mm^2.
    """
    q = np.asarray(q, dtype=float)
    alpha = np.asarray(p.alpha)
    f = attachments(X, p) - elbows(q, p)
    slide = np.array([-p.r, -p.r, p.r, p.r])  # d(slide along x)/d(phi): half A, then half B

    A = np.column_stack([f, slide * f[:, 0]])
    k = -p.L1 * ((f[:, 0] * np.cos(alpha) + f[:, 1] * np.sin(alpha)) * np.sin(q) + f[:, 2] * np.cos(q))
    return A, np.diag(k)


def motor_speeds(X, q, Xdot, p):
    """qdot = B^-1 A Xdot."""
    A, B = jacobians(X, q, p)
    return A @ np.asarray(Xdot, dtype=float) / np.diag(B)


def motor_accelerations(X, q, Xdot, Xddot, p):
    """qddot = B^-1 (A Xddot + h), from the time derivative of f . pdot = f . edot.

    h_i = |fdot_i|^2 + L1 qdot_i^2 (f_i . g_i), with g_i the unit vector along arm i, motor to elbow.
    """
    q = np.asarray(q, dtype=float)
    Xdot = np.asarray(Xdot, dtype=float)
    alpha = np.asarray(p.alpha)
    A, B = jacobians(X, q, p)
    qdot = A @ Xdot / np.diag(B)

    f = attachments(X, p) - elbows(q, p)
    ca, sa, cq, sq = np.cos(alpha), np.sin(alpha), np.cos(q), np.sin(q)
    g = np.column_stack([ca * cq, sa * cq, -sq])
    edot = -p.L1 * qdot[:, None] * np.column_stack([ca * sq, sa * sq, cq])
    pdot = np.tile(Xdot[:3], (4, 1))
    pdot[:, 0] += np.array([-p.r, -p.r, p.r, p.r]) * Xdot[3]
    fdot = pdot - edot

    h = np.sum(fdot**2, axis=1) + p.L1 * qdot**2 * np.sum(f * g, axis=1)
    return (A @ np.asarray(Xddot, dtype=float) + h) / np.diag(B)


def fk(q, X0, p, tol=1e-9, max_iter=50):
    """Pose X for the motor angles q, by Newton's method from the guess X0. nan if it fails.

    The derivative of the constraints with respect to the pose is 2 A. Several poses can share the
    same motor angles: the result is normally the one closest to X0. tol is on X, in mm and rad.
    """
    X = np.array(X0, dtype=float)
    for _ in range(max_iter):
        A, _ = jacobians(X, q, p)
        try:
            step = np.linalg.solve(2 * A, -constraints(X, q, p))
        except np.linalg.LinAlgError:
            break
        X = X + step
        if np.max(np.abs(step)) < tol:
            return X
    return np.full(4, np.nan)


def condition_numbers(X, q, p, Lc):
    """Condition numbers of the normalised A, of B, and of the normalised B^-1 A.

    The rotation is replaced by the length Lc phi, so that all columns of A are in mm.
    inf at a singularity.
    """
    A, B = jacobians(X, q, p)
    A = A / np.array([1, 1, 1, Lc])
    k = np.abs(np.diag(B))
    if k.min() == 0:
        return np.linalg.cond(A), np.inf, np.inf
    return np.linalg.cond(A), k.max() / k.min(), np.linalg.cond(A / np.diag(B)[:, None])
