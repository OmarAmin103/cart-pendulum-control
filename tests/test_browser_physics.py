"""The browser demo must give the same answer as the Python model."""
import json
import pathlib
import shutil
import subprocess

import pytest

from cartpend import FAST_PID, GENTLE_PID, HAND_TUNED, SWING_DAMPED, Plant, simulate

ROOT = pathlib.Path(__file__).parents[1]


@pytest.mark.skipif(shutil.which("node") is None, reason="needs Node.js")
def test_the_demo_uses_the_same_gains():
    js = 'console.log(JSON.stringify(require("./docs/physics.js").GAINS))'
    demo = json.loads(subprocess.check_output(["node", "-e", js], cwd=ROOT))
    for name, g in (("original", HAND_TUNED), ("fast", FAST_PID), ("gentle", GENTLE_PID), ("damped", SWING_DAMPED)):
        assert demo[name] == dict(Kp=g.Kp, Ki=g.Ki, Kd=g.Kd, Kth=g.Kth)


@pytest.mark.skipif(shutil.which("node") is None, reason="needs Node.js")
@pytest.mark.parametrize("g", [HAND_TUNED, FAST_PID, GENTLE_PID, SWING_DAMPED])
@pytest.mark.parametrize("push", [0.0, 5.0])      # 5 rad/s swings the rod far enough to reach the cap
def test_javascript_matches_python(g, push):
    p = Plant()
    start = [0.2, 0, 0, push, p.k * 0.2 / (p.Kt * g.Ki)] if push else [0] * 5
    js = f"""const {{PLANT, step}} = require("./docs/physics.js");
    let z = {start}; for (let i = 0; i < 2500; i++) z = step(z, {{Kp:{g.Kp},Ki:{g.Ki},Kd:{g.Kd},Kth:{g.Kth}}}, 0.2, PLANT, 0.002);
    console.log(JSON.stringify(z));"""
    x, _, th, _, _ = json.loads(subprocess.check_output(["node", "-e", js], cwd=ROOT))
    r = simulate(g, T=5.0, push=push)
    assert x == pytest.approx(r["x"][-1], abs=1e-6)
    assert th == pytest.approx(r["th"][-1], abs=1e-6)
