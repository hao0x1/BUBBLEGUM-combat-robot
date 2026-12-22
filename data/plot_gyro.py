"""Draws the gyro graph from tuning-capture.csv. Needs matplotlib."""
import csv
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

rows = list(csv.DictReader(open("tuning-capture.csv")))

def run(name):
    r = [x for x in rows if x["mode"] == name]
    return [float(x["tMs"]) / 1000 for x in r], [float(x["yawRate"]) for x in r]

# The gyro read 9731 counts while standing still. At the +-250 deg/s range
# there are 131 counts per deg/s, so the top of the range is only 176 deg/s away.
clip = (32767 - 9731.32) / 131

plt.rcParams.update({"font.family": "serif", "font.size": 10})
fig, ax = plt.subplots(figsize=(7.2, 3.6), dpi=170)
t, y = run("TURN_R")
ax.plot(t, y, "o-", ms=3.5, color="tab:red", label="right turn")
t, y = run("TURN_L")
ax.plot(t, [abs(v) for v in y], "s-", ms=3.5, color="tab:blue", label="left turn (sign flipped)")
ax.axhline(clip, color="k", lw=1, ls="--", label=f"most it can read turning right, {clip:.0f} deg/s")
ax.set_xlabel("time (s)")
ax.set_ylabel("turn rate (deg/s)")
ax.set_xlim(0, 2.5)
ax.set_ylim(20, 220)
ax.minorticks_on()
ax.grid(True, which="major", color="0.75", lw=0.7)
ax.grid(True, which="minor", color="0.9", lw=0.4)
ax.legend(loc="lower right", fancybox=False, edgecolor="k", framealpha=1)
ax.set_title("Turning on the spot, gyro at the ±250 deg/s setting", fontsize=10)
fig.tight_layout()
fig.savefig("../photos/gyro-clipping.png")
