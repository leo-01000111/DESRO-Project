"""Pick-and-place test cycle: 25 mm up, 300 mm across with a 90 degree turn, 25 mm down, and back.

The platform stops at every corner. Each of the 6 straight moves follows the same degree 5
polynomial, and the cycle time is split so that all moves have the same peak acceleration.
Units: mm, rad and s.
"""

import numpy as np

from kinematics import condition_numbers, ik, motor_accelerations, motor_speeds

HEIGHT = 25.0        # vertical moves
WIDTH = 300.0        # horizontal moves
TURN = np.pi / 2     # rotation during the horizontal moves
CYCLE_TIME = 0.5     # full cycle, there and back

LENGTHS = np.array([HEIGHT, WIDTH, HEIGHT, HEIGHT, WIDTH, HEIGHT])


def quintic(tau):
    """s, s' and s'' for tau in [0, 1]: from 0 to 1, with s' = s'' = 0 at both ends."""
    tau = np.asarray(tau, dtype=float)
    s = 10 * tau**3 - 15 * tau**4 + 6 * tau**5
    ds = 30 * tau**2 - 60 * tau**3 + 30 * tau**4
    dds = 60 * tau - 180 * tau**2 + 120 * tau**3
    return s, ds, dds


def move_times(cycle_time=CYCLE_TIME):
    """Duration of each move. The peak acceleration is proportional to D / T^2, so T ~ sqrt(D)."""
    share = np.sqrt(LENGTHS)
    return cycle_time * share / share.sum()


def corners(centre, heading=0.0):
    """The 7 poses (x, y, z, phi) at which the platform stops.

    centre: (x, y, z), middle of the 300 mm move projected on the pick-and-place height.
    heading: direction of the 300 mm move, counterclockwise from x. phi goes from -45 to +45 degrees.
    """
    x, y, z = centre
    half = WIDTH / 2 * np.array([np.cos(heading), np.sin(heading)])
    a = [x - half[0], y - half[1], z, -TURN / 2]
    d = [x + half[0], y + half[1], z, +TURN / 2]
    up = np.array([0, 0, HEIGHT, 0])
    a, d = np.array(a), np.array(d)
    return np.array([a, a + up, d + up, d, d + up, a + up, a])


def cycle(t, centre, heading=0.0, cycle_time=CYCLE_TIME):
    """Pose, velocity and acceleration of the platform at the times t, one row (x, y, z, phi) each."""
    t = np.atleast_1d(np.asarray(t, dtype=float))
    X = corners(centre, heading)
    T = move_times(cycle_time)
    start = np.concatenate([[0], np.cumsum(T)[:-1]])
    i = np.clip(np.searchsorted(start, t, side="right") - 1, 0, len(T) - 1)  # current move

    s, ds, dds = quintic(np.clip((t - start[i]) / T[i], 0, 1))
    delta = X[i + 1] - X[i]
    return (X[i] + s[:, None] * delta,
            (ds / T[i])[:, None] * delta,
            (dds / T[i]**2)[:, None] * delta)


def evaluate(p, centre, Lc, heading=0.0, cycle_time=CYCLE_TIME, n=501):
    """Run the test cycle on the robot p. Returns None if any pose is out of reach.

    Otherwise a dict: peak motor speed (rad/s) and acceleration (rad/s^2), and the largest
    condition numbers met on the path, for the normalised A, for B and for the normalised B^-1 A.
    """
    t = np.linspace(0, cycle_time, n)
    speeds, accelerations, kappas = [], [], []
    for X, Xdot, Xddot in zip(*cycle(t, centre, heading, cycle_time)):
        q = ik(X, p)
        if np.any(np.isnan(q)):
            return None
        speeds.append(motor_speeds(X, q, Xdot, p))
        accelerations.append(motor_accelerations(X, q, Xdot, Xddot, p))
        kappas.append(condition_numbers(X, q, p, Lc))
    kappa_A, kappa_B, kappa_J = np.max(kappas, axis=0)
    return {
        "speed": np.max(np.abs(speeds)),
        "acceleration": np.max(np.abs(accelerations)),
        "kappa_A": kappa_A,
        "kappa_B": kappa_B,
        "kappa_J": kappa_J,
    }
