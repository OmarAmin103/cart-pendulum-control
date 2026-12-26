"""Nonlinear cart-pendulum: a spring-and-damper cart with a uniform rod hanging from it.

The equations come from the Lagrange-Euler method, with cart position x and rod angle th
(th = 0 means the rod hangs straight down):

    (M + m) x'' + (m l / 2) cos(th) th'' = (m l / 2) sin(th) th'^2 - mu x' - k x + F
    (m l / 2) cos(th) x'' + (m l^2 / 3) th'' = -(m g l / 2) sin(th)

A rack-and-pinion actuator drives the cart: F = Kt * u.
"""
from dataclasses import dataclass, replace

import numpy as np
from scipy.integrate import solve_ivp


@dataclass(frozen=True)
class Plant:
    M: float = 5.0    # cart mass [kg]
    m: float = 1.0    # rod mass [kg]
    k: float = 10.0   # spring stiffness [N/m]
    l: float = 0.5    # rod length [m]
    mu: float = 0.7   # cart damping [N s/m]
    g: float = 9.81   # gravity [m/s^2]
    Kt: float = 0.5   # actuator constant [N per unit command]

    def changed(self, **kw):
        return replace(self, **kw)

    def accelerations(self, x, xd, th, thd, F):
        c, s = np.cos(th), np.sin(th)
        a11, a12, a22 = self.M + self.m, 0.5 * self.m * self.l * c, self.m * self.l**2 / 3
        b1 = 0.5 * self.m * self.l * thd**2 * s - self.mu * xd - self.k * x + F
        b2 = -0.5 * self.m * self.g * self.l * s
        det = a11 * a22 - a12**2
        return (a22 * b1 - a12 * b2) / det, (a11 * b2 - a12 * b1) / det

    def energy(self, x, xd, th, thd):
        """Kinetic + potential energy (used by the tests to check the equations)."""
        kinetic = (0.5 * (self.M + self.m) * xd**2
                   + 0.5 * self.m * self.l * np.cos(th) * xd * thd
                   + self.m * self.l**2 * thd**2 / 6)
        potential = 0.5 * self.k * x**2 + 0.5 * self.m * self.g * self.l * (1 - np.cos(th))
        return kinetic + potential


SWING_CAP = 0.26   # largest value of sin(th) the controller reacts to


@dataclass(frozen=True)
class Gains:
    """u = Kp e + Ki (integral of e) - Kd x' + Kth sin(th)

    The derivative acts on the measured velocity, so a step in the target causes no kick.
    Kth is the swing-damping term: it feeds the rod angle back into the cart. For the small angles of a
    normal move sin(th) is simply th. The term is capped at about 15 degrees of swing, so a hard hit on
    the rod can't throw the cart off the rail.
    """
    Kp: float
    Ki: float
    Kd: float
    Kth: float = 0.0

    def command(self, target, x, xd, th, ei):
        swing = np.clip(np.sin(th), -SWING_CAP, SWING_CAP)
        return self.Kp * (target - x) + self.Ki * ei - self.Kd * xd + self.Kth * swing


HAND_TUNED = Gains(180, 40, 120)             # the original coursework controller
FAST_PID = Gains(98, 35, 58)                 # least swing of the plain PIDs that arrive as fast as SWING_DAMPED
GENTLE_PID = Gains(6.5, 11.7, 21.4)          # the plain PID that finishes the whole job soonest (both: scripts/tune_pid.py)
SWING_DAMPED = Gains(200, 40, 120, Kth=100)  # the upgrade


def simulate(gains, target=0.2, T=20.0, plant=Plant(), n=8001, push=0.0):
    """Closed-loop response. Returns a dict of arrays.

    push = 0: the cart starts at rest at zero and moves to the target.
    push > 0: the cart already holds the target and the rod is hit, giving it this angular speed [rad/s].
    """
    start = [0.0] * 5
    if push:
        start = [target, 0.0, 0.0, push, plant.k * target / (plant.Kt * gains.Ki)]

    def f(_, z):
        x, xd, th, thd, ei = z
        F = plant.Kt * gains.command(target, x, xd, th, ei)
        xdd, thdd = plant.accelerations(x, xd, th, thd, F)
        return [xd, xdd, thd, thdd, target - x]

    t = np.linspace(0, T, n)
    x, xd, th, thd, ei = solve_ivp(f, (0, T), start, t_eval=t, rtol=1e-8, atol=1e-10).y
    return dict(t=t, x=x, xd=xd, th=th, thd=thd, target=target,
                F=plant.Kt * gains.command(target, x, xd, th, ei))


def simulate_steps(gains, delay=0.0, first=1.0, wait=0.0, target=0.2, T=20.0, h=0.002, plant=Plant()):
    """The same move in small fixed steps (RK4), for two things simulate() can't do.

    delay: every motor command arrives this many seconds late.
    first, wait: the target moves in two steps, this fraction at once and the rest after `wait` seconds.
    """
    z, late, log = np.zeros(5), [0.0] * round(delay / h), []
    for n in range(round(T / h)):
        aim = target * (first if n * h < wait else 1)
        late.append(plant.Kt * gains.command(aim, *z[:3], z[4]))
        F = late.pop(0)
        log.append([*z, F])

        def f(s):
            xdd, thdd = plant.accelerations(*s[:4], F)
            return np.array([s[1], xdd, s[3], thdd, aim - s[0]])
        a = f(z); b = f(z + h / 2 * a); c = f(z + h / 2 * b); d = f(z + h * c)
        z = z + h / 6 * (a + 2 * b + 2 * c + d)
    x, _, th, _, _, F = np.array(log).T
    return dict(t=np.arange(len(log)) * h, x=x, th=th, target=target, F=F)


def open_loop(x0=0.5, T=20.0, plant=Plant(), n=8001):
    """Free response: pull the cart to x0 and let go, with no controller."""
    def f(_, z):
        x, xd, th, thd = z
        xdd, thdd = plant.accelerations(x, xd, th, thd, 0.0)
        return [xd, xdd, thd, thdd]

    t = np.linspace(0, T, n)
    x, xd, th, thd = solve_ivp(f, (0, T), [x0, 0, 0, 0], t_eval=t, rtol=1e-9, atol=1e-11).y
    return dict(t=t, x=x, xd=xd, th=th, thd=thd)
