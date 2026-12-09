import numpy as np
import pytest

import moonfall_stack as stack


def test_center_velocity_includes_rotation():
    R = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
    w = np.array([1., 0., 0.])
    p, v = stack.center(np.zeros(3), np.zeros(3), R, w)
    assert 0.08 < p[2] < .09
    assert .08 < v[0] < .09


def test_wrench_is_about_welded_center():
    R = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
    f, tau = stack.wrench(R, np.zeros(3), np.zeros(3), np.array([1., 0., 0.]))
    np.testing.assert_allclose(R @ f, [1., 0., 0.])
    np.testing.assert_allclose(tau + np.cross(-stack.ARM, f), np.zeros(3))


@pytest.mark.parametrize("spin", [100., -100., 200.])
def test_rate_brake_and_rest_to_rest_reference(spin):
    w = np.array([0., 0., np.radians(spin)])
    for _ in range(500):
        f, tau = stack.wrench(np.eye(3), w, np.zeros(3), np.zeros(3))
        w += .02 * np.linalg.solve(stack.INERTIA, tau - np.cross(w, stack.INERTIA @ w))
    assert np.degrees(np.linalg.norm(w)) < .1
    delta = np.array([10., 0., 1.])
    for t in (0., 10., 20., 50., 70.):
        p, v, a, end = stack.reference(delta, t)
        assert np.linalg.norm(v) <= .35 and np.linalg.norm(a) <= .15
        if t in (0., 70.):
            np.testing.assert_allclose(v, 0.)
            np.testing.assert_allclose(a, 0.)
            np.testing.assert_allclose(p, delta if end else 0.)
    assert end


def test_crossing_waypoint_is_not_settling():
    assert not stack.within_gate(.01, .1, .5)
    assert not stack.within_gate(.01, .01, 2.)
    assert not stack.within_gate(.11, .01, .5)
    assert stack.within_gate(.09, .019, .9)


def test_reset_during_motion_does_not_move_waypoint():
    v = np.array([.3, 0., 0.])
    odom = stack.StackOdometry(np.zeros(3), v, 17)
    for i in range(1, 21):
        reset = i >= 10
        x = i*.1*v
        p, vel = odom.update(.1, x + np.array([10., 2., -1.])*reset, v, 17+reset, v*0.)
        np.testing.assert_allclose(p, x)
        np.testing.assert_allclose(vel, v)


def test_nozzle_force_pure_yaw_and_axial_push():
    forces = np.zeros(16)
    forces[:8:2] = .5
    np.testing.assert_allclose(stack.nozzle_force(forces), [0., 0., 0.])
    forces[9::2] = .25
    np.testing.assert_allclose(stack.nozzle_force(forces), [0., 0., -1.])


def test_velocity_reset_not_converted_to_false_origin_shift():
    zero = np.zeros(3)
    odom = stack.StackOdometry(zero, zero, 0)
    odom.p[0] = .15  # ordinary observer lag; raw positions remain continuous
    odom.update(.02, zero, zero, 1, zero)
    np.testing.assert_allclose(odom.shift, zero)
