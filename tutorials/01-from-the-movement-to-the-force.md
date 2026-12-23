# Lesson 1. How much force does a movement need?

Code for this lesson: [lesson01_from_the_movement_to_the_force.py](lesson01_from_the_movement_to_the_force.py)

Suppose you want to raise a weight slowly, without jerks, and stop at the right place. How hard do you have to push at each instant?

You could try a push, see what happens, correct it, and try again. There is an easier way. Decide the movement first, as if you were drawing it, and then calculate the force that would produce it.

## An arm with one joint

Our arm is half a meter long and carries 2 kg at the end. It starts horizontal and we want it 60° higher after one second. This is the movement we choose, on the left:

![Left: the angle of the arm we want. Right: the torque that the motor has to give](images/lesson01_plan_and_torque.png)

It starts and ends gently. Once we have it, we also know its acceleration at every instant, and the force comes from Newton's second law:

```python
def torque_for(angle, acceleration):
    """From the movement to the force: the torque that produces this acceleration."""
    return INERTIA * acceleration + gravity(angle)
```

The first part speeds the arm up or slows it down. The second part holds its weight. The result is the curve on the right.

```text
Raising the arm 60 degrees in 1 second:
  just to hold it when it is horizontal: 9.81 N m
  hardest moment of the movement:        12.81 N m, after 0.21 s
```

Our motor can give up to 15 N m, so this movement is possible. We found out without trying it.

A robot arm with six joints works in the same way if each joint has its own motor. The formulas are longer, but the order is the same: first the movement, then the forces. Engineers have a name for the systems that allow this. They say that they are *flat*, and that is where the word **flatness** in the title of the study comes from.

## Playing the recording without looking

So we have a list of forces. Can we just play it and close our eyes? Only if the arm is exactly as we thought:

```text
Where the arm ends if we apply the calculated torque without looking:
  the mass is what we thought:   60.0 degrees
  the mass is  1 % larger:       46.1 degrees
  the mass is 10 % larger:      -37.5 degrees
```

![Angle of the arm in the three cases. With 10 % more mass, the arm falls](images/lesson01_blind.png)

With 20 grams more, the arm ends 14° below its goal. With 200 grams more, it falls. Nobody knows a robot perfectly, so a controller has to look at the arm all the time and correct. That is lesson 2.

## Try it yourself

1. How hard does the motor have to push if we take three seconds instead of one?
   <details><summary>Answer</summary>

   10.13 N m at the hardest moment instead of 12.81. The lesson prints it. Most of that is the weight of the arm, and going slowly does not remove it.
   </details>

2. Where is the arm hardest to hold still, at the start or at the end?
   <details><summary>Answer</summary>

   At the start, when it is horizontal: 9.81 N m. At 60° the weight is almost above the joint and holding it takes half, 4.9 N m. You can feel the same with your own arm.
   </details>

Next: [looking ahead with a weak motor](02-looking-ahead-with-a-weak-motor.md)
