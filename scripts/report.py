"""Print every number used in the README."""
import numpy as np

from cartpend import (FAST_PID, GENTLE_PID, HAND_TUNED, SWING_DAMPED, Gains, Plant, simulate, simulate_steps,
                      step_metrics)

COLUMNS = [("original PID", HAND_TUNED), ("fast PID", FAST_PID), ("gentle PID", GENTLE_PID), ("swing damping", SWING_DAMPED)]
ROWS = [("Cart in place and rod still after (s)", "done_s"), ("Cart in place after (s)", "settling_s"), ("Rod still after (s)", "swing_s"),
        ("Rise time, 10-90% (s)", "rise_s"), ("Overshoot (%)", "overshoot_pct"),
        ("Largest rod angle (deg)", "peak_swing_deg"), ("Largest motor force (N)", "peak_force_N")]
CHANGES = [("rod half as heavy", dict(m=.5)), ("rod twice as heavy", dict(m=2.)), ("rod 30% shorter", dict(l=.35)),
           ("rod 50% longer", dict(l=.75)), ("cart 20% lighter", dict(M=4.)), ("cart 30% heavier", dict(M=6.5)),
           ("spring 30% softer", dict(k=7.)), ("spring 30% stiffer", dict(k=13.))]


def table(title, rows):
    print(f"\n{title}\n{'':38}" + "".join(f"{name:>16}" for name, _ in COLUMNS))
    for label, values in rows:
        print(f"{label:38}" + "".join(f"{v:16.2f}" for v in values))


def main():
    results = [step_metrics(simulate(g)) for _, g in COLUMNS]
    table("0.2 m move", [(label, [m[key] for m in results]) for label, key in ROWS])

    strict = [step_metrics(simulate(g), band=0.01)["done_s"] for _, g in COLUMNS]
    table("The same move with a stricter 1% band", [("Cart in place and rod still after (s)", strict)])

    changed = {label: [step_metrics(simulate(g, T=40, n=16001, plant=Plant().changed(**c))) for _, g in COLUMNS] for label, c in CHANGES}
    for title, key in (("Whole job", "done_s"), ("Rod still", "swing_s"), ("Cart in place", "settling_s")):
        table(f"{title} after (s), when the machine changes and the gains do not", [(k, [m[key] for m in v]) for k, v in changed.items()])

    only = step_metrics(simulate(Gains(180, 40, 120, Kth=100)))
    print(f"\nOriginal gains plus the swing term only: whole job done in {only['done_s']:.2f} s, rod still after {only['swing_s']:.2f} s")

    rows = [simulate(g, T=40, n=16001, push=2.6) for _, g in COLUMNS]
    table("Rod hit while the cart holds its target", [
        ("Cart back in place and rod still (s)", [step_metrics(r)["done_s"] for r in rows]),
        ("Rod still after (s)", [step_metrics(r)["swing_s"] for r in rows]),
        ("Cart pushed off target by up to (cm)", [np.abs(r["x"] - 0.2).max() * 100 for r in rows]),
        ("Rod swings up to (deg)", [step_metrics(r)["peak_swing_deg"] for r in rows])])

    soft = Gains(100, 23, 83, Kth=140)
    move, hit = step_metrics(simulate(soft)), simulate(soft, T=40, n=16001, push=2.6)
    print(f"\nSwing damping with softer gains: {move['done_s']:.2f} s with {move['peak_force_N']:.0f} N, but {np.abs(hit['x'] - 0.2).max() * 100:.0f} cm off target when hit")

    table("Whole job after (s) when the motor reacts late (20 = never)", [
        (f"{ms} ms delay", [step_metrics(simulate_steps(g, delay=ms / 1000))["done_s"] for _, g in COLUMNS]) for ms in (40, 80, 100)])

    print("\nThe fast PID with the target moved in two steps: 56% at once and the rest after 0.54 s")
    for name, plant in (("normal rod", Plant()), ("rod 50% longer", Plant().changed(l=.75))):
        m = step_metrics(simulate_steps(FAST_PID, first=0.56, wait=0.54, plant=plant))
        print(f"{name:38}whole job {m['done_s']:.2f} s, largest force {m['peak_force_N']:.1f} N")

    better = step_metrics(simulate(Gains(150, 30, 90, Kth=80)))
    print(f"\nSwing damping with gains from a search: {better['done_s']:.2f} s with {better['peak_force_N']:.0f} N")


if __name__ == "__main__":
    main()
