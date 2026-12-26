import numpy as np
import pytest

from cartpend import FAST_PID, GENTLE_PID, HAND_TUNED, SWING_DAMPED, Gains, Plant, open_loop, simulate, simulate_steps, step_metrics


def test_energy_is_conserved_without_damping():
    p = Plant(mu=0.0)
    r = open_loop(plant=p)
    e = p.energy(r["x"], r["xd"], r["th"], r["thd"])
    assert np.ptp(e) / e[0] < 1e-6


def test_energy_only_falls_with_damping():
    p = Plant()
    r = open_loop(plant=p)
    e = p.energy(r["x"], r["xd"], r["th"], r["thd"])
    assert np.all(np.diff(e) < 1e-7)
    assert e[-1] < 0.5 * e[0]


def test_original_controller_matches_the_coursework_results():
    m = step_metrics(simulate(HAND_TUNED))
    assert m["rise_s"] == pytest.approx(1.08, abs=0.02)
    assert m["overshoot_pct"] == pytest.approx(3.0, abs=0.1)
    assert m["settling_s"] == pytest.approx(4.9, abs=0.1)


def test_integral_action_removes_the_spring_offset():
    without = step_metrics(simulate(Gains(180, 0, 120), T=60))["final_error_pct"]
    with_ki = step_metrics(simulate(HAND_TUNED, T=60))["final_error_pct"]
    assert without > 5 and with_ki < 0.1


def test_swing_damping_finishes_the_whole_job_before_both_tuned_pids():
    new, fast, gentle = (step_metrics(simulate(g))["done_s"] for g in (SWING_DAMPED, FAST_PID, GENTLE_PID))
    assert new < 0.55 * gentle and new < 0.2 * fast


def test_the_fast_pid_really_is_as_fast_as_swing_damping():
    assert step_metrics(simulate(FAST_PID))["settling_s"] == pytest.approx(step_metrics(simulate(SWING_DAMPED))["settling_s"], abs=0.1)


def test_no_plain_pid_in_a_random_search_beats_the_gentle_one():
    rng, best = np.random.default_rng(5), step_metrics(simulate(GENTLE_PID))["done_s"]
    for scale in [*rng.uniform(0.6, 1.6, (60, 3)), *rng.uniform(0.9, 1.1, (60, 3))]:
        g = Gains(GENTLE_PID.Kp * scale[0], GENTLE_PID.Ki * scale[1], GENTLE_PID.Kd * scale[2])
        assert step_metrics(simulate(g, n=2001))["done_s"] > best - 0.05


def test_the_swing_term_alone_makes_the_difference():
    alone = step_metrics(simulate(Gains(180, 40, 120, Kth=100)))
    assert alone["done_s"] < 0.25 * step_metrics(simulate(HAND_TUNED))["done_s"]


CHANGES = [dict(m=0.5), dict(m=2.0), dict(l=0.35), dict(l=0.75), dict(M=4.0), dict(M=6.5), dict(k=7.0), dict(k=13.0)]


@pytest.mark.parametrize("change", CHANGES)
def test_swing_damping_still_finishes_first_when_the_machine_changes(change):
    p = Plant().changed(**change)
    new, fast, gentle = (step_metrics(simulate(g, T=40, plant=p))["done_s"] for g in (SWING_DAMPED, FAST_PID, GENTLE_PID))
    assert new < 0.7 * min(fast, gentle)


@pytest.mark.parametrize("push", [1.0, 2.6, 5.0, 8.0])
def test_a_hard_push_does_not_throw_the_cart_off_the_rail(push):
    r = simulate(SWING_DAMPED, T=40, push=push)
    assert np.abs(r["x"]).max() < 0.42
    assert abs(r["x"][-1] - 0.2) < 0.004 and abs(r["th"][-1]) < 0.01


def test_metrics_work_in_both_directions():
    a, b = step_metrics(simulate(SWING_DAMPED, target=0.2)), step_metrics(simulate(SWING_DAMPED, target=-0.2))
    assert a == pytest.approx(b, rel=1e-3)


def test_small_steps_give_the_same_answer_as_the_main_solver():
    for g in (FAST_PID, SWING_DAMPED):
        assert step_metrics(simulate_steps(g))["done_s"] == pytest.approx(step_metrics(simulate(g))["done_s"], abs=0.01)


def test_swing_damping_copes_with_a_motor_delay_of_80_ms_but_not_100():
    assert step_metrics(simulate_steps(SWING_DAMPED, delay=0.08))["done_s"] < 2
    assert step_metrics(simulate_steps(SWING_DAMPED, delay=0.10))["done_s"] > 19
    assert step_metrics(simulate_steps(FAST_PID, delay=0.10))["done_s"] < 10


def test_moving_the_target_in_two_steps_also_works_but_only_for_one_rod():
    shaped = dict(first=0.56, wait=0.54)
    assert step_metrics(simulate_steps(FAST_PID, **shaped))["done_s"] == pytest.approx(1.68, abs=0.02)
    assert step_metrics(simulate_steps(FAST_PID, plant=Plant(l=0.75), **shaped))["done_s"] > 7
