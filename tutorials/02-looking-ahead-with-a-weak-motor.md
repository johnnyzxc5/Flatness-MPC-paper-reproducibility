# Lesson 2. What if the motor is weaker than usual?

Code for this lesson: [lesson02_looking_ahead_with_a_weak_motor.py](lesson02_looking_ahead_with_a_weak_motor.py)

When you drive on a mountain road you do not look at the front of the car. You look at the next bend, decide what to do with the steering wheel, do the first bit of it, and look again.

The controllers of the study work like that. Fifty times per second they imagine the next 0.3 seconds, choose the best way to push, apply only the first 0.02 seconds of it, and start again. This is called **model predictive control**, or MPC.

## Imagining the future is easy if you think in accelerations

Lesson 1 gives us a shortcut. If we choose accelerations, the future is a simple sum: from the acceleration comes the speed, and from the speed comes the angle. The formula of lesson 1 then tells us which torque we need.

The controller has two wishes and one rule:

* be close to the plan,
* do not change the torque abruptly,
* and never ask for more than the motor can give.

This is the heart of the program:

```python
    # Two wishes: be close to the plan, and do not change the torque abruptly
    wishes = np.vstack([push / 0.1, 0.03 * arm.INERTIA * change / arm.LIMIT])
    targets = np.concatenate([(plan_ahead - coasting) / 0.1, 0.03 * before / arm.LIMIT])
    # One rule: never ask for more torque than the motor has left
    most = strength * arm.LIMIT
    rule = (-most - weight) / arm.INERTIA, (most - weight) / arm.INERTIA
    accelerations = lsq_linear(wishes, targets, rule).x
```

## A motor that has lost a quarter of its strength

Now the motor gets weak. It gives 75 % of what we ask, so instead of 15 N m it can give at most 11.25. The movement of lesson 1 needs 12.81. What happens depends on what the controller knows:

![Angle of the arm and torque of the motor with three controllers](images/lesson02_three_controllers.png)

```text
                                        worst error    arrives at
healthy motor, 1 s                        0.0 deg      60.0 deg
weak motor, nobody knows, 1 s            15.3 deg      59.9 deg
weak motor, the controller knows, 1 s     9.5 deg      60.0 deg
weak motor, the controller knows, 2 s     0.0 deg      60.0 deg
```

* **Nobody knows.** The arm falls behind. The controller sees it and asks for more, but the motor has no more to give. When the arm catches up it is going too fast, and the motor has to brake as hard as it can.
* **The controller knows, and keeps the plan.** It is better and still not good. No controller can get 12.81 N m from a motor that gives 11.25.
* **The controller knows, and takes more time.** The arm follows the new plan and the torque is smooth.

## How much more time?

We try longer and longer trips until the hardest moment fits, with a small reserve of 3 %:

```text
The weak motor can give 11.25 N m. How long should the movement take?
  1.00 s needs 12.81 N m: too much
  1.25 s needs 11.72 N m: too much
  1.50 s needs 11.13 N m: too much
  2.00 s needs 10.55 N m: it fits
```

There is a limit to this trick. Going slowly saves the effort of speeding up, but not the effort of holding the weight. If the motor could not give 9.81 N m, the arm would fall at any speed.

## The same idea in the robot of the study

![The six-joint arm moves while its second motor loses half of its strength](images/weak_motor.gif)

This is one of the simulations of the study, with a Kinova Gen3 arm. Between 0.5 and 0.8 seconds, the second motor goes from 39 N m to 19.5. Every 0.1 seconds, a part of the program called the *supervisor* checks if the rest of the trip still fits in what the motors can give. Here it does not, so it makes a slower plan, and the robot arrives after 3.5 seconds instead of 3.

The real controller has more things to handle than our example: six joints that push on each other, limits of speed and acceleration, noise in the measurements, and a correction that learns the difference between the real robot and the model. One thing is made easier. The controller is told how much strength the motor has left. In a real robot, another program would have to find that out.

## Try it yourself

1. Open the lesson and change `WEAK` to 0.70. How long does the movement have to be now?
   <details><summary>Answer</summary>

   Three seconds. The motor can give 10.5 N m, and with the reserve only 10.19. The two-second trip needs 10.55 and the three-second one 10.13.
   </details>

2. And with 0.60?
   <details><summary>Answer</summary>

   No duration fits, and the program says so and stops. The motor gives 9 N m and just holding the arm takes 9.81. A real robot would need a different answer, for example using its brakes.
   </details>

Next: [reading the results](03-reading-the-results.md)
