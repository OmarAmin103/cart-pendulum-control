import numpy as np


def step_metrics(r, band=0.02, swing_limit_deg=0.5):
    """How well a move went. "done_s" is the whole job: the cart stays within 2% of the target and the rod within 0.5 degrees."""
    t, th = r["t"], np.degrees(r["th"])
    x = r["x"] / r["target"]          # 1.0 means "on target", whichever way the cart moves

    def last_time_outside(mask):
        i = np.flatnonzero(mask)
        return 0.0 if i.size == 0 else float(t[min(i[-1] + 1, t.size - 1)])

    settling, swing = last_time_outside(np.abs(x - 1) > band), last_time_outside(np.abs(th) > swing_limit_deg)
    return dict(
        done_s=max(settling, swing),
        rise_s=float(t[np.argmax(x >= 0.9)] - t[np.argmax(x >= 0.1)]),
        overshoot_pct=float(max(0.0, x.max() - 1) * 100),
        settling_s=settling,
        swing_s=swing,
        peak_swing_deg=float(np.abs(th).max()),
        final_error_pct=float(abs(x[-1] - 1) * 100),
        peak_force_N=float(np.abs(r["F"]).max()),
    )
