"""An arm with a single joint, used in lessons 1 and 2.

It is a teaching example. The robot of the study has six joints, and its
model is in simulation/frozen.
"""
import numpy as np

MASS = 2.0                       # kg, at the end of the arm
LENGTH = 0.5                     # m
INERTIA = MASS * LENGTH**2       # kg m^2
LIMIT = 15.0                     # N m, the most that a healthy motor can give
GOAL = np.deg2rad(60)            # the arm starts horizontal and goes up 60 degrees


def plan(t, duration):
    """The movement we want: angle, speed and acceleration at time t."""
    s = np.clip(np.asarray(t, float) / duration, 0, 1)
    angle = GOAL * (10 * s**3 - 15 * s**4 + 6 * s**5)
    speed = GOAL * (30 * s**2 - 60 * s**3 + 30 * s**4) / duration
    acceleration = GOAL * (60 * s - 180 * s**2 + 120 * s**3) / duration**2
    return angle, speed, acceleration


def gravity(angle, mass=MASS):
    """Torque needed just to hold the arm still."""
    return mass * 9.81 * LENGTH * np.cos(angle)


def torque_for(angle, acceleration):
    """From the movement to the force: the torque that produces this acceleration."""
    return INERTIA * acceleration + gravity(angle)


def move(angle, speed, torque, seconds, mass=MASS):
    """What the arm does when the motor pushes with this torque."""
    step = seconds / 20
    for _ in range(20):
        acceleration = (torque - gravity(angle, mass)) / (mass * LENGTH**2)
        speed = speed + step * acceleration
        angle = angle + step * speed
    return angle, speed
