"""Lesson 1. From the movement to the force.

Read it next to the page 01-from-the-movement-to-the-force.md.
"""
import matplotlib.pyplot as plt
import numpy as np

import one_joint as arm

BLUE, ORANGE, AQUA = "#257de0", "#f47230", "#00b894"

# Step 1. First decide the movement, then calculate the force
t = np.linspace(0, 1, 1001)
angle, speed, acceleration = arm.plan(t, 1)
torque = arm.torque_for(angle, acceleration)
print("Raising the arm 60 degrees in 1 second:")
print(f"  just to hold it when it is horizontal: {arm.gravity(0):.2f} N m")
print(f"  hardest moment of the movement:        {torque.max():.2f} N m, after {t[torque.argmax()]:.2f} s")

# Step 2. The same movement at other speeds
print("\nHardest moment if we take more time:")
for duration in (1, 1.5, 2, 3):
    angle_d, _, acceleration_d = arm.plan(t * duration, duration)
    print(f"  {duration:3.1f} s: {arm.torque_for(angle_d, acceleration_d).max():.2f} N m")


# Step 3. Play the recording without looking at the arm
def play_blind(mass):
    step = 0.001
    angle, speed, path = 0.0, 0.0, []
    for k in range(1000):
        wanted, _, push = arm.plan(k * step, 1)
        path.append(angle)
        angle, speed = arm.move(angle, speed, arm.torque_for(wanted, push), step, mass)
    return np.rad2deg(path + [angle])


exact, one, ten = play_blind(arm.MASS), play_blind(1.01 * arm.MASS), play_blind(1.10 * arm.MASS)
print("\nWhere the arm ends if we apply the calculated torque without looking:")
print(f"  the mass is what we thought: {exact[-1]:6.1f} degrees")
print(f"  the mass is  1 % larger:     {one[-1]:6.1f} degrees")
print(f"  the mass is 10 % larger:     {ten[-1]:6.1f} degrees")

# Pictures
plt.rcParams.update({"font.size": 11, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.grid": True, "grid.color": "#e3e3e3", "axes.axisbelow": True})
fig, (left, right) = plt.subplots(1, 2, figsize=(9, 3.6), num="lesson01_plan_and_torque")
left.plot(t, np.rad2deg(angle), color=BLUE, lw=2)
left.set(title="We choose the movement...", xlabel="Time (s)", ylabel="Angle of the arm (degrees)")
right.plot(t, torque, color=ORANGE, lw=2)
right.axhline(arm.LIMIT, color="#333333", lw=1.5)
right.text(1, arm.LIMIT + 0.25, "the most that the motor can give", ha="right")
right.set(title="...and calculate the force", xlabel="Time (s)", ylabel="Torque of the motor (N m)", ylim=(0, 17))
fig.tight_layout(w_pad=3)

fig, ax = plt.subplots(figsize=(9, 3.8), num="lesson01_blind")
for path, color, name in ((exact, BLUE, "the mass is what we thought"),
                          (one, ORANGE, "1 % larger"), (ten, AQUA, "10 % larger")):
    ax.plot(t, path, color=color, lw=2, label=name)
ax.set(title="Playing the recording without looking", xlabel="Time (s)", ylabel="Angle of the arm (degrees)")
ax.legend(frameon=False, loc="lower left")
fig.tight_layout()
plt.show()
