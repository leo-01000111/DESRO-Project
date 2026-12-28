import numpy as np
import sympy as sp

from kinematics import (
    Params, attachments, condition_numbers, constraints, elbows, fk, ik, jacobians,
    motor_accelerations, motor_speeds,
)

P = Params(R=200, L1=300, L2=700, a=70, b=45, r=25)  # arbitrary test dimensions


def test_elbows_arms_horizontal():
    s = 500 / np.sqrt(2)  # R + L1 = 500, on the diagonals
    expected = [[s, s, 0], [-s, s, 0], [-s, -s, 0], [s, -s, 0]]
    np.testing.assert_allclose(elbows(np.zeros(4), P), expected, atol=1e-9)


def test_elbows_arms_straight_down():
    s = 200 / np.sqrt(2)  # directly below the motors
    expected = [[s, s, -300], [-s, s, -300], [-s, -s, -300], [s, -s, -300]]
    np.testing.assert_allclose(elbows(np.full(4, np.pi / 2), P), expected, atol=1e-9)


def test_leg_along_x_matches_the_2d_formula():
    p = Params(R=200, L1=300, L2=700, a=70, b=45, r=25, alpha=(0.0,))
    expected = [[200 + 300 * np.cos(0.7), 0, -300 * np.sin(0.7)]]
    np.testing.assert_allclose(elbows([0.7], p), expected, atol=1e-9)


def test_attachments_without_rotation():
    expected = [[80, 65, -600], [-60, 65, -600], [-60, -25, -600], [80, -25, -600]]
    np.testing.assert_allclose(attachments([10, 20, -600, 0], P), expected)


def test_positive_turn_slides_the_halves_apart():
    phi = np.pi / 2
    move = attachments([0, 0, -600, phi], P) - attachments([0, 0, -600, 0], P)
    s = 25 * phi  # half A goes to -x, half B to +x, nothing else moves
    np.testing.assert_allclose(move, [[-s, 0, 0], [-s, 0, 0], [s, 0, 0], [s, 0, 0]], atol=1e-9)


def test_constraints_vanish_when_the_forearm_has_length_L2():
    # leg along x, arm horizontal: E = (500, 0, 0). P is placed 700 away, on a (420, 0, 560) offset.
    p = Params(R=200, L1=300, L2=700, a=0, b=0, r=25, alpha=(0.0,) * 4)
    X = [500 - 420, 0, -560, 0]
    np.testing.assert_allclose(constraints(X, np.zeros(4), p), 0, atol=1e-6)


def test_constraints_sign():
    p = Params(R=200, L1=300, L2=700, a=0, b=0, r=25, alpha=(0.0,) * 4)
    assert np.all(constraints([80, 0, -570, 0], np.zeros(4), p) > 0)  # P too far
    assert np.all(constraints([80, 0, -550, 0], np.zeros(4), p) < 0)  # P too close


def test_ik_hand_example():
    # P at (d, t, h) = (-130, 0, -600) from the motor
    p = Params(R=200, L1=300, L2=700, a=0, b=0, r=25, alpha=(0.0,) * 4)
    X = [70, 0, -600, 0]
    np.testing.assert_allclose(np.degrees(ik(X, p)), 8.6, atol=0.05)
    np.testing.assert_allclose(np.degrees(ik(X, p, elbow_out=False)), -164.2, atol=0.05)


def test_ik_closes_the_legs_on_random_poses():
    rng = np.random.default_rng(0)
    for _ in range(200):
        X = rng.uniform([-150, -150, -750, -np.pi / 2], [150, 150, -500, np.pi / 2])
        for elbow_out in (True, False):
            q = ik(X, P, elbow_out)
            assert np.all(np.isfinite(q))
            np.testing.assert_allclose(constraints(X, q, P), 0, atol=1e-6)
        assert np.all(np.sin(ik(X, P) - ik(X, P, False)) != 0)  # two distinct solutions


def test_ik_out_of_reach():
    assert np.all(np.isnan(ik([0, 0, -1100, 0], P)))


def random_poses(n):
    rng = np.random.default_rng(1)
    return rng.uniform([-150, -150, -750, -np.pi / 2], [150, 150, -500, np.pi / 2], size=(n, 4))


def test_jacobians_predict_the_motor_speeds():
    # move the platform a little, and compare the change of the IK with B^-1 A Xdot
    rng = np.random.default_rng(2)
    dt = 1e-5
    for X in random_poses(200):
        Xdot = rng.uniform(-1, 1, 4) * [100, 100, 100, 1]
        A, B = jacobians(X, ik(X, P), P)
        qdot = (ik(X + Xdot * dt, P) - ik(X - Xdot * dt, P)) / (2 * dt)
        np.testing.assert_allclose(np.linalg.solve(B, A @ Xdot), qdot, atol=1e-6)


def test_jacobians_match_sympy():
    # c = f . f - L2^2 differentiated symbolically: dc/dX = 2 A and dc/dq = -2 B
    x, y, z, phi = X = sp.symbols("x y z phi")
    q = sp.symbols("q1:5")
    signs = [(1, 1, -1), (-1, 1, -1), (-1, -1, 1), (1, -1, 1)]  # of a, b and r
    c = []
    for qi, alpha, (sa, sb, sr) in zip(q, (45, 135, 225, 315), signs):
        alpha = sp.rad(alpha)
        rho = P.R + P.L1 * sp.cos(qi)
        e = sp.Matrix([rho * sp.cos(alpha), rho * sp.sin(alpha), -P.L1 * sp.sin(qi)])
        f = sp.Matrix([x + sa * P.a + sr * P.r * phi, y + sb * P.b, z]) - e
        c.append(f.dot(f) - P.L2**2)
    c = sp.Matrix(c)
    dX = sp.lambdify([X, q], c.jacobian(X))
    dq = sp.lambdify([X, q], c.jacobian(q))
    for pose in random_poses(20):
        joints = ik(pose, P)
        A, B = jacobians(pose, joints, P)
        np.testing.assert_allclose(A, dX(pose, joints) / 2, atol=1e-6)
        np.testing.assert_allclose(B, -dq(pose, joints) / 2, atol=1e-6)


def test_motor_accelerations_match_finite_differences():
    rng = np.random.default_rng(3)
    dt = 1e-4
    for X in random_poses(200):
        V = rng.uniform(-1, 1, 4) * [100, 100, 100, 1]
        acc = rng.uniform(-1, 1, 4) * [1000, 1000, 1000, 10]
        before, now, after = (ik(X + V * s + acc * s**2 / 2, P) for s in (-dt, 0, dt))
        expected = (after - 2 * now + before) / dt**2
        np.testing.assert_allclose(motor_accelerations(X, now, V, acc, P), expected, atol=1e-4)


def test_motor_acceleration_hand_example():
    # arm horizontal, forearm vertical, platform sliding sideways at constant speed
    p = Params(R=200, L1=300, L2=600, a=0, b=0, r=25, alpha=(0.0,) * 4)
    X, q, V = [500, 0, -600, 0], np.zeros(4), [900, 0, 0, 0]
    np.testing.assert_allclose(motor_speeds(X, q, V, p), 0, atol=1e-12)
    np.testing.assert_allclose(motor_accelerations(X, q, V, np.zeros(4), p), 900**2 / (300 * 600))


def test_fk_recovers_the_pose():
    for X in random_poses(200):
        guess = X + [20, -20, 20, 0.2]
        np.testing.assert_allclose(fk(ik(X, P), guess, P), X, atol=1e-6)


def home(p, z):
    """Forearm components |fx|, |fy|, |fz| at the pose (0, 0, z, 0)."""
    X = [0, 0, z, 0]
    q = ik(X, p)
    return X, q, np.abs(attachments(X, p) - elbows(q, p))[0]


def test_conditioning_at_the_home_pose():
    # the columns of A are orthogonal there, so with Lc = r kappa is a ratio of forearm components
    X, q, F = home(P, -600)
    kappa_A, kappa_B, kappa_J = condition_numbers(X, q, P, Lc=P.r)
    np.testing.assert_allclose(kappa_A, F.max() / F.min())
    np.testing.assert_allclose(kappa_B, 1)
    np.testing.assert_allclose(kappa_J, kappa_A)
    A, _ = jacobians(X, q, P)
    np.testing.assert_allclose(np.linalg.det(A), 16 * P.r * F[0]**2 * F[1] * F[2])


def test_stretched_leg_is_a_serial_singularity():
    p = Params(R=200, L1=300, L2=700, a=0, b=0, r=25, alpha=(0.0,) * 4)
    q = np.full(4, np.pi / 6)
    X = [200 + 1000 * np.cos(np.pi / 6), 0, -500, 0]
    np.testing.assert_allclose(np.diag(jacobians(X, q, p)[1]), 0, atol=1e-9)


SANDBOX_KAPPA = [
    ([0, 0, -600, 0], 7.981382),
    ([100, -50, -650, 0.7], 8.360108),
    ([-150, 0, -575, -0.785], 8.163891),
]


def test_kappa_matches_the_sandbox():
    # values from sandbox/kinematics.js, conditioning(X, P) with these parameters and Lc = 100
    for X, expected in SANDBOX_KAPPA:
        np.testing.assert_allclose(condition_numbers(X, ik(X, P), P, Lc=100)[2], expected, rtol=1e-5)
