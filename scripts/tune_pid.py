"""Search for the strongest plain PIDs, so the comparison with swing damping is fair. Takes a few minutes.

fast:   settles within 1.25 s, like swing damping does, and then leaves the least swing
gentle: finishes the whole job soonest (cart in place and rod still), at any speed
Both may use at most 20 N of force and 5% overshoot. The best spots are flat: gains a few percent away from
FAST_PID and GENTLE_PID in cartpend/model.py give the same times to within 0.05 s.
"""
from scipy.optimize import differential_evolution

from cartpend import Gains, simulate, step_metrics

BOUNDS = [(1, 250), (1, 80), (1, 150)]   # Kp, Ki, Kd


def search(goal):
    def cost(v):
        r = simulate(Gains(*v), T=20, n=2001)
        if r["x"].size < 2001 or abs(r["x"]).max() > 1:
            return 1e6
        m = step_metrics(r)
        return goal(m) + 5 * max(0, m["peak_force_N"] - 20) + 2 * max(0, m["overshoot_pct"] - 5)
    return Gains(*differential_evolution(cost, BOUNDS, seed=2, maxiter=40, popsize=14, polish=False).x)


if __name__ == "__main__":
    for name, goal in (("fast", lambda m: m["swing_s"] + 50 * max(0, m["settling_s"] - 1.25)), ("gentle", lambda m: m["done_s"])):
        gains = search(goal)
        print(name, [round(float(v), 1) for v in (gains.Kp, gains.Ki, gains.Kd)])
        print({k: round(v, 2) for k, v in step_metrics(simulate(gains)).items()})
