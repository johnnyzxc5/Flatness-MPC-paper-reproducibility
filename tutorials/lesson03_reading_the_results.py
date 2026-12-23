"""Lesson 3. Reading the results of the study.

Read it next to the page 03-reading-the-results.md. It only opens the small
tables stored in the folder "reference", so it needs neither MATLAB nor the
simulations.
"""
from pathlib import Path

import matplotlib.pyplot as plt
import pandas as pd

BLUE, ORANGE = "#257de0", "#f47230"
tables = Path(__file__).resolve().parent.parent / "reference"
PATHS = {"Inertia": "path A", "GravityReverse": "path B"}

# Step 1. Thirty pairs of simulations on each path
pairs = pd.read_csv(tables / "resumen_pareado.csv")
MEASURES = {
    "TV_cmd": "changes in the commands",
    "cartesian_rmse_motion_mm": "error of the hand",
    "rmse_actual_motion_rad": "error of the joints",
    "full_tick_p95_ms": "computing time",
}
print("Change with the flatness controller, compared with the other one (average and interval, %):")
for measure, name in MEASURES.items():
    for path, label in PATHS.items():
        row = pairs[(pairs.metric == measure) & (pairs.profile == path)].iloc[0]
        print(f"  {name:24s} {label}: {row.mean_paired_change_percent:6.1f}   "
              f"[{row.ci_low:.1f}, {row.ci_high:.1f}]   better in {row.wins} of {row.n}")

# Step 2. How large are these numbers?
print("\nAverage error of the hand while it moves (mm):")
for path, label in PATHS.items():
    row = pairs[(pairs.metric == "cartesian_rmse_motion_mm") & (pairs.profile == path)].iloc[0]
    print(f"  {label}: {row.flatness_mean:.3f} with flatness, {row.ltv_mean:.3f} with the other one")

# Step 3. When does the difference appear?
windows = pd.read_csv(tables / "aporte_absoluto_TV.csv")
print("\nShare of the improvement in the commands that comes from the time when the robot is holding still:")
for path, label in PATHS.items():
    row = windows[(windows.window == "hold") & (windows.profile == path)].iloc[0]
    print(f"  {label}: {row.share_of_total_absolute_saving_percent:.0f} %")

# Step 4. Did the robot arrive?
print("\nGoals reached, and simulations that went over the acceleration limit:")
blocks = pd.read_csv(tables / "cumplimiento_por_bloque.csv").set_index(["block", "controller"])
for block, name in (("random", "random failures"), ("initial", "starting away from the plan")):
    a, b = blocks.loc[(block, "Observer")], blocks.loc[(block, "LTVObserver")]
    print(f"  {name:28s} flatness {a.goals:2d} of {a.runs} (over the limit: {a.ddq_violations:2d})"
          f"   other {b.goals:2d} of {b.runs} (over the limit: {b.ddq_violations:2d})")

# Picture
plt.rcParams.update({"font.size": 11, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.spines.left": False, "axes.axisbelow": True})
fig, ax = plt.subplots(figsize=(9, 3.9), num="lesson03_pairs")
for shift, color, (path, label) in ((-0.13, BLUE, ("Inertia", "path A")), (0.13, ORANGE, ("GravityReverse", "path B"))):
    rows = [pairs[(pairs.metric == m) & (pairs.profile == path)].iloc[0] for m in MEASURES]
    y = [k + shift for k in range(len(rows))]
    ax.hlines(y, [r.ci_low for r in rows], [r.ci_high for r in rows], color=color, lw=2.5)
    ax.plot([r.mean_paired_change_percent for r in rows], y, "o", color=color, ms=9, mec="white", label=label)
ax.axvline(0, color="#333333", lw=1.2)
ax.text(0.5, -0.62, "no difference", va="center")
ax.set_yticks(range(len(MEASURES)), MEASURES.values())
ax.set(ylim=(3.5, -0.8), xlim=(-40, 10), xlabel="Change with the flatness controller (%). To the left of zero, it does better")
ax.tick_params(axis="y", length=0)
ax.grid(axis="x", color="#e3e3e3")
ax.legend(frameon=False, loc="upper left", ncols=2, bbox_to_anchor=(0, 1.12))
fig.tight_layout()
plt.show()
