"""Draws the two straight-line graphs from tuning-capture.csv. Needs matplotlib."""
import csv
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

rows = list(csv.DictReader(open("tuning-capture.csv")))

def run(mode, column):
    r = [x for x in rows if x["mode"] == mode]
    return [float(x["tMs"]) / 1000 for x in r], [float(x[column]) for x in r]

def heading(mode):
    """Add up the turn rate to get how far the nose has turned, in degrees."""
    t, rate = run(mode, "yawRate")
    h = [0.0]
    for i in range(1, len(t)):
        h.append(h[-1] + (rate[i] + rate[i - 1]) / 2 * (t[i] - t[i - 1]))
    return t, h

def finish(ax, name):
    ax.set_xlabel("time (s)")
    ax.set_xlim(0, 5)
    ax.minorticks_on()
    ax.grid(True, which="major", color="0.75", lw=0.7)
    ax.grid(True, which="minor", color="0.9", lw=0.4)
    ax.figure.tight_layout()
    ax.figure.savefig("../photos/" + name)

plt.rcParams.update({"font.family": "serif", "font.size": 10})
box = dict(fancybox=False, edgecolor="k", framealpha=1)

fig, ax = plt.subplots(figsize=(7.2, 3.6), dpi=170)
ax.plot(*heading("REV"), "o-", ms=3.5, color="tab:red", label="reverse")
ax.plot(*heading("FWD"), "s-", ms=3.5, color="tab:blue", label="forward")
t, assist = run("REV", "assist")
off = [x == 0 and t[i] > 0.3 for i, x in enumerate(assist)]
ax.fill_between(t, -20, 60, where=off, step="mid", color="0.85", label="gyro help off (reverse)")
ax.set_ylabel("how far it turned (deg)")
ax.set_ylim(-20, 60)
ax.legend(loc="upper left", ncol=1, **box)
ax.set_title("Driving straight for 5 seconds, steering stick centred", fontsize=10)
finish(ax, "straight-line.png")

# The code added a fixed -0.024 to the steering when reversing. The gyro
# correction is what it added on top to keep the robot straight.
t, corr = run("REV", "corrApplied")
fig, ax = plt.subplots(figsize=(7.2, 3.6), dpi=170)
ax.plot(t, corr, "o-", ms=3.5, color="tab:red", label="gyro correction")
mean = sum(corr) / len(corr)
ax.axhline(mean, color="tab:red", lw=1.2, ls=":", label=f"its average, {mean:+.3f}")
ax.axhline(-0.024, color="k", lw=1, ls="--", label="my fixed correction, -0.024")
ax.set_ylabel("steering added (1 = full stick)")
ax.set_ylim(-0.08, 0.16)
ax.legend(loc="upper right", **box)
ax.set_title("Reversing: the gyro was cancelling my own correction", fontsize=10)
finish(ax, "reverse-correction.png")
