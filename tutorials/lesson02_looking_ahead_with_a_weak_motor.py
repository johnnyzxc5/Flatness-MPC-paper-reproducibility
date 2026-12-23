"""Lesson 2. Looking ahead, with a motor that gets weak.

Read it next to the page 02-looking-ahead-with-a-weak-motor.md.
"""
import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import lsq_linear

import one_joint as arm

BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"
TICK = 0.02                      # s, the controller decides 50 times per second
STEPS = 15                       # it looks 15 decisions ahead: 0.3 s
WEAK = 0.75                      # the motor has lost a quarter of its strength

# push[i, j]: how much the angle after i+1 ticks grows with the acceleration of tick j
i, j = np.mgrid[1:STEPS + 1, 0:STEPS]
push = np.where(j < i, TICK**2 * (i - j - 0.5), 0.0)
change = np.eye(STEPS) - np.eye(STEPS, k=-1)


def look_ahead(angle, speed, plan_ahead, strength, last_torque):
    """Choose the accelerations of the next 0.3 s. Return the torque of the first one."""
    weight = arm.gravity(angle)                                   # taken as constant during the 0.3 s
    coasting = angle + speed * TICK * np.arange(1, STEPS + 1)     # where the arm goes without any push
    before = np.zeros(STEPS)
    before[0] = last_torque - weight
    # Two wishes: be close to the plan, and do not change the torque abruptly
    wishes = np.vstack([push / 0.1, 0.03 * arm.INERTIA * change / arm.LIMIT])
    targets = np.concatenate([(plan_ahead - coasting) / 0.1, 0.03 * before / arm.LIMIT])
    # One rule: never ask for more torque than the motor has left
    most = strength * arm.LIMIT
    rule = (-most - weight) / arm.INERTIA, (most - weight) / arm.INERTIA
    accelerations = lsq_linear(wishes, targets, rule).x
    return arm.INERTIA * accelerations[0] + weight


def run(duration, real_strength, believed_strength, seconds=3):
    angle, speed, torque, history = 0.0, 0.0, arm.gravity(0), []
    for k in range(round(seconds / TICK)):
        t = k * TICK
        plan_ahead = arm.plan(t + TICK * np.arange(1, STEPS + 1), duration)[0]
        torque = look_ahead(angle, speed, plan_ahead, believed_strength, torque)
        command = np.clip(torque / believed_strength, -arm.LIMIT, arm.LIMIT)
        received = real_strength * command                        # what a weak motor really gives
        history.append((t, angle, arm.plan(t, duration)[0], received))
        angle, speed = arm.move(angle, speed, received, TICK)
    return np.array(history).T


def time_needed(strength):
    """Try longer and longer durations until the hardest moment fits."""
    for duration in (1, 1.25, 1.5, 2, 3, 4):
        angle, _, acceleration = arm.plan(np.linspace(0, duration, 1001), duration)
        needed = arm.torque_for(angle, acceleration).max()
        fits = needed <= 0.97 * strength * arm.LIMIT              # keep 3 % in reserve
        print(f"  {duration:4.2f} s needs {needed:5.2f} N m: {'it fits' if fits else 'too much'}")
        if fits:
            return duration
    raise SystemExit("No duration fits: the motor is too weak to hold the arm.")


# Step 1. A healthy motor
healthy = run(1, 1, 1)
# Step 2. The motor gets weak and nobody tells the controller
unaware = run(1, WEAK, 1)
# Step 3. The controller knows, and keeps the same plan
aware = run(1, WEAK, WEAK)
# Step 4. The controller knows and takes more time
print(f"The weak motor can give {WEAK * arm.LIMIT:.2f} N m. How long should the movement take?")
duration = time_needed(WEAK)
slower = run(duration, WEAK, WEAK)

print("\n                                        worst error    arrives at")
for name, h in (("healthy motor, 1 s", healthy), ("weak motor, nobody knows, 1 s", unaware),
                ("weak motor, the controller knows, 1 s", aware),
                (f"weak motor, the controller knows, {duration} s", slower)):
    print(f"{name:38s} {np.rad2deg(np.abs(h[1] - h[2]).max()):6.1f} deg    {np.rad2deg(h[1, -1]):6.1f} deg")

# Pictures
plt.rcParams.update({"font.size": 11, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.grid": True, "grid.color": "#e3e3e3", "axes.axisbelow": True})
fig, axes = plt.subplots(2, 3, figsize=(10.5, 5.6), sharex=True, sharey="row", num="lesson02_three_controllers")
for column, (title, h) in enumerate((("Nobody knows", unaware), ("It knows, same plan", aware),
                                     ("It knows and slows down", slower))):
    top, bottom = axes[:, column]
    top.plot(h[0], np.rad2deg(h[2]), color="#333333", lw=1.5, ls="--", label="plan")
    top.plot(h[0], np.rad2deg(h[1]), color=BLUE, lw=2, label="arm")
    top.set_title(title)
    for side in (-1, 1):
        bottom.axhline(side * WEAK * arm.LIMIT, color="#333333", lw=1.5)
    bottom.plot(h[0], h[3], color=ORANGE, lw=2)
    bottom.set_xlabel("Time (s)")
axes[0, 0].set(ylabel="Angle (degrees)")
axes[0, 0].legend(frameon=False, loc="lower right")
axes[1, 0].set(ylabel="Torque received (N m)", ylim=(-14, 15))
axes[1, 0].text(3, WEAK * arm.LIMIT + 0.7, "the most that the weak motor gives", ha="right", fontsize=10)
fig.tight_layout()
plt.show()
