import numpy as np

from cycle import corners, cycle, evaluate, move_times, quintic
from kinematics import Params, ik

CENTRE = (0, 0, -600)


def test_quintic_end_conditions():
    np.testing.assert_allclose(quintic(0), [0, 0, 0], atol=1e-12)
    np.testing.assert_allclose(quintic(1), [1, 0, 0], atol=1e-12)


def test_the_moves_fill_the_cycle():
    T = move_times()
    np.testing.assert_allclose(T.sum(), 0.5)
    np.testing.assert_allclose(T[1] / T[0], np.sqrt(300 / 25))


def test_same_peak_acceleration_on_every_move():
    t = np.linspace(0, 0.5, 200001)
    acc = np.linalg.norm(cycle(t, CENTRE)[2][:, :3], axis=1)
    edges = np.concatenate([[0], np.cumsum(move_times())])
    peaks = [acc[(t >= a) & (t <= b)].max() for a, b in zip(edges[:-1], edges[1:])]
    np.testing.assert_allclose(peaks, 10 / np.sqrt(3) * 25 / move_times()[0]**2, rtol=1e-5)


def test_the_platform_stops_at_the_corners():
    edges = np.concatenate([[0], np.cumsum(move_times())])
    X, V, A = cycle(edges, CENTRE)
    np.testing.assert_allclose(X, corners(CENTRE), atol=1e-6)
    np.testing.assert_allclose(V, 0, atol=1e-6)
    np.testing.assert_allclose(A, 0, atol=1e-3)


def test_velocity_and_acceleration_are_the_derivatives():
    dt = 1e-6
    t = np.linspace(0.001, 0.499, 997)
    edges = np.cumsum(move_times())
    t = t[np.abs(t[:, None] - edges).min(axis=1) > 2 * dt]  # the acceleration has a kink at the corners
    before, now, after = (cycle(t + k * dt, CENTRE, heading=0.4) for k in (-1, 0, 1))
    np.testing.assert_allclose((after[0] - before[0]) / (2 * dt), now[1], atol=1e-2)
    np.testing.assert_allclose((after[1] - before[1]) / (2 * dt), now[2], atol=5)


def test_evaluate():
    p = Params(R=200, L1=300, L2=700, a=70, b=45, r=25)
    result = evaluate(p, CENTRE, Lc=100)
    # peak motor acceleration against finite differences of the inverse kinematics
    dt = 1e-5
    t = np.linspace(dt, 0.5 - dt, 5001)
    q = [np.array([ik(X, p) for X in cycle(t + s, CENTRE)[0]]) for s in (-dt, 0, dt)]
    speed = np.abs(q[2] - q[0]).max() / (2 * dt)
    acceleration = np.abs(q[2] - 2 * q[1] + q[0]).max() / dt**2
    np.testing.assert_allclose(result["speed"], speed, rtol=1e-3)
    np.testing.assert_allclose(result["acceleration"], acceleration, rtol=1e-2)


def test_evaluate_out_of_reach():
    p = Params(R=200, L1=300, L2=700, a=70, b=45, r=25)
    assert evaluate(p, (0, 0, -1100), Lc=100) is None
