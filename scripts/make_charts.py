"""Create the charts used in the README."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from cartpend import FAST_PID, GENTLE_PID, HAND_TUNED, SWING_DAMPED, Gains, simulate, step_metrics

ORANGE, GREEN, GREY, BLUE, INK, SOFT = "#b34a14", "#0b6e69", "#93a3ae", "#2d5b8a", "#15232e", "#4d5d69"
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 11, "axes.edgecolor": "#d3dadf", "axes.labelcolor": SOFT,
                     "xtick.color": SOFT, "ytick.color": SOFT, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.titlelocation": "left", "axes.titleweight": "bold", "axes.titlesize": 12.5, "axes.titlecolor": INK})

runs = [("Fast PID", FAST_PID, ORANGE, "--"), ("Gentle PID", GENTLE_PID, BLUE, "-."), ("Swing damping", SWING_DAMPED, GREEN, "-")]
fig, ax = plt.subplots(1, 2, figsize=(12, 4.6), width_ratios=[1.35, 1])
for name, g, c, style in runs:
    r = simulate(g)
    done = step_metrics(r)["done_s"]
    ax[0].plot(r["t"], np.degrees(r["th"]), color=c, lw=2.1, ls=style, label=f"{name}: all still after {done:.1f} s")
    ax[1].plot(r["t"], r["x"] * 100, color=c, lw=2.1, ls=style)
ax[0].axhline(0, color="#d3dadf", lw=1, zorder=0)
ax[0].set(title="Rod angle (degrees)", xlabel="Time (s)", xlim=(0, 11), ylim=(-8, 13.5), yticks=[-5, 0, 5, 10])
ax[0].legend(frameon=False, loc="upper right")
ax[1].axhline(20, color=INK, lw=.9, ls=":")
ax[1].text(5.95, 20.6, "target", ha="right", color=SOFT, fontsize=10)
ax[1].set(title="Cart position (cm)", xlabel="Time (s)", xlim=(0, 6), ylim=(0, 23))
fig.tight_layout(w_pad=3)
fig.savefig("media/comparison.png", dpi=150)
plt.close(fig)

fig, ax = plt.subplots(1, 3, figsize=(12, 3.7), sharey=True)
for axis, key, values, title in ((ax[0], "Kp", (60, 180, 400), "Kp: speed. Too little drifts past"),
                                 (ax[1], "Ki", (0, 40, 150), "Ki: removes the leftover error"),
                                 (ax[2], "Kd", (0, 60, 120), "Kd: brakes. At zero it's unstable")):
    base = dict(Kp=180, Ki=40, Kd=120)
    others = iter(((GREY, "-"), (BLUE, "-.")))
    for v in values:
        used = v == base[key]
        c, style = (ORANGE, "--") if used else next(others)
        r = simulate(Gains(**{**base, key: v}), T=8)
        axis.plot(r["t"], r["x"] * 100, color=c, ls=style, lw=2, label=f"{key} = {v}" + (" (original)" if used else ""))
    axis.axhline(20, color=INK, lw=.9, ls=":")
    axis.set(title=title, xlabel="Time (s)", xlim=(0, 8), ylim=(-19, 42))
    axis.legend(frameon=False, fontsize=9.5, loc="lower right")
ax[0].set_ylabel("Cart position (cm)")
fig.tight_layout()
fig.savefig("media/gain_study.png", dpi=150)
