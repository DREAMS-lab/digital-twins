"""Post-latch mechanics in the orbital frame (+X along-track, +Z radial).

Pure math; nothing here commands a simulator or reads its truth stream.
"""
import numpy as np

# Express the two base links and two camera links in the seated chaser's FLU frame.
MASSES = np.array([2., 2., .01, .01])
OFFSETS = np.array([[0., 0., 0.], [0., 0., .17], [-.06, 0., .075], [.09, 0., .03]])
MASS = sum(MASSES)
ARM = MASSES @ OFFSETS / MASS  # chaser origin -> stack center
INERTIA = np.diag([2 * .0216666667 + 2e-5, 2 * .0216666667 + 2e-5, .08 + 2e-5])
for mass, arm in zip(MASSES, OFFSETS - ARM):
    INERTIA += mass * (np.dot(arm, arm) * np.eye(3) - np.outer(arm, arm))

POS_GATE, SPEED_GATE, RATE_GATE_DPS, DWELL = .1, .02, 1., 5.


def center(p, v, R, w):
    """Local position and velocity of the welded center from chaser odometry (body gyro)."""
    return p + R @ ARM, v + R @ np.cross(w, ARM)


def nozzle_force(nozzles):
    """Reconstruct body force from MoonfallDynamics' 16 measured nonnegative nozzle forces."""
    f = nozzles[::2] - nozzles[1::2]
    return np.array([(-f[0]-f[1]+f[2]+f[3])/np.sqrt(2),
                     (f[0]-f[1]+f[2]-f[3])/np.sqrt(2), sum(f[4:])])


class StackOdometry:
    """Short-horizon odometry: propagate measured thrust, correct with PX4 p/v.

    An EKF reset can change the local origin without moving the stack. Bridge
    such a discontinuity at the propagated pose, retaining the capture datum.
    """
    def __init__(self, p, v, reset):
        self.p, self.v = p.copy(), v.copy()
        self.shift, self.reset = np.zeros(3), reset
        self.last_raw = p.copy()

    def update(self, dt, p, v, reset, acceleration):
        self.p += self.v * dt + .5 * acceleration * dt**2
        self.v += acceleration * dt
        if self.reset != reset:
            # The counter also changes for velocity/heading resets. Do not
            # turn ordinary filter lag into a permanent position-origin shift.
            jump = p - self.last_raw - v * dt
            if np.linalg.norm(jump) > .03:
                self.shift -= jump
            self.reset = reset
        self.last_raw = p.copy()
        self.p += (1. - np.exp(-dt/3.)) * (p + self.shift - self.p)
        self.v += (1. - np.exp(-dt/1.5)) * (v - self.v)
        return self.p.copy(), self.v.copy()


def reference(delta, elapsed):
    """Rest-to-rest quintic; peak reference speed <= .35 m/s and acceleration <= .15 m/s²."""
    distance = np.linalg.norm(delta)
    duration = max(4., 1.875 * distance / .35, np.sqrt(5.78 * distance / .15))
    k = np.clip(elapsed / duration, 0., 1.)
    s = k**3 * (10. - 15.*k + 6.*k*k)
    v = 30.*k*k * (1.-k)**2 / duration
    a = 60.*k*(1.-k)*(1.-2.*k) / duration**2
    return s*delta, v*delta, a*delta, elapsed >= duration


def limit(x, magnitude):
    return x * min(1., magnitude / max(np.linalg.norm(x), 1e-12))


def wrench(R, w, att_err, force_world):
    """A bounded center force plus angular feedback; transform moment to the chaser origin."""
    f = R.T @ limit(force_world, 1.35)
    alpha = limit(3.*att_err - 3.*w, .75)
    tau = INERTIA @ alpha + np.cross(w, INERTIA @ w) + np.cross(ARM, f)
    return f, tau


def within_gate(err, speed, rate):
    return err < POS_GATE and speed < SPEED_GATE and rate < RATE_GATE_DPS
