# Lesson 3. Which controller did better, and how sure are we?

Code for this lesson: [lesson03_reading_the_results.py](lesson03_reading_the_results.py)

The study compares two controllers. Both look 0.3 seconds ahead, respect the same limits, and slow down with the same supervisor. They differ in how they imagine the future:

* One uses a different approximation of the robot for each of the 15 instants that it looks ahead. The study calls it **LTV**, from *linear time-varying*.
* The other uses the shortcut of the first two lessons. It thinks in accelerations, so the future is always the same simple sum, and it only has to translate them into torques once, with the robot in its present pose. The study calls it **flatness**.

Less work, then. But is it worse? To find out, the study runs 232 simulations.

## Comparing in pairs

Imagine that you want to know which of two pairs of running shoes is faster. If one runner tries the first pair on Monday and another runner tries the second pair on a rainy Tuesday, you learn little. It is better if the same person runs with both, on the same day and the same road, and you look at the difference.

The study does that. In each of 30 random cases, the masses and the friction of the arm are a bit different from what the controller believes, the measurements have some noise, and the second motor fails at a different moment. Both controllers face exactly the same case. This is repeated with two different movements, called path A and path B.

```text
Change with the flatness controller, compared with the other one (average and interval, %):
  changes in the commands  path A:  -17.6   [-17.8, -17.4]   better in 30 of 30
  changes in the commands  path B:  -18.2   [-18.4, -18.0]   better in 30 of 30
  error of the hand        path A:  -21.4   [-25.1, -17.2]   better in 28 of 30
  error of the hand        path B:  -31.4   [-37.3, -25.2]   better in 30 of 30
  error of the joints      path A:   -1.4   [-6.8, 5.2]   better in 23 of 30
  error of the joints      path B:  -10.2   [-13.3, -7.0]   better in 27 of 30
  computing time           path A:  -12.4   [-13.2, -11.5]   better in 30 of 30
  computing time           path B:  -12.6   [-13.7, -11.8]   better in 30 of 30
```

*Changes in the commands* adds up every change in what the motors are asked to do, up or down, during the whole simulation. A calm controller has a low number. The *computing time* depends on the computer.

## The numbers in brackets

An average of 30 cases depends on which 30 cases you happened to get. The brackets show how much the average moves when we repeat the calculation many times with those cases drawn at random.

![Average change and interval of each measure on the two paths](images/lesson03_pairs.png)

Look at the vertical line. If the interval is entirely to its left, the improvement is clear. That happens in seven of the eight rows. In the other one, the error of the joints on path A, the interval goes from -6.8 to +5.2, so we cannot say which controller is better. The flatness controller won in 23 of 30 cases there, but in a few it did much worse, up to 45 %.

## A large percentage of a small number

A 31 % smaller error sounds like a lot. In millimeters it looks different:

```text
Average error of the hand while it moves (mm):
  path A: 0.100 with flatness, 0.129 with the other one
  path B: 0.134 with flatness, 0.181 with the other one
```

Both controllers are very precise in simulation. The difference is clear, and it is five hundredths of a millimeter.

There is something similar in the commands. Most of the improvement does not come from the movement itself. It comes from the time when the robot has already arrived and is holding still:

```text
Share of the improvement in the commands that comes from the time when the robot is holding still:
  path A: 84 %
  path B: 88 %
```

## Did the robot arrive?

```text
Goals reached, and simulations that went over the acceleration limit:
  random failures              flatness 60 of 60 (over the limit: 11)   other 51 of 60 (over the limit: 12)
  starting away from the plan  flatness  2 of 2 (over the limit:  0)   other  0 of 2 (over the limit:  2)
```

To count as arrived, every joint has to stay within about one degree of the goal, almost still, during the whole last second. The flatness controller did it in all the random cases and the other one in 51 of 60. The second row has only two simulations per controller, so it is a hint and not much more.

The acceleration limit is a weak point of both. Each of them went over it in about one of every five random cases.

## What these results cannot tell you

* They are simulations. The controllers have not been tested here on a real robot.
* There is one robot, two movements, and one motor that fails, always the second one.
* The controller is told how strong the motor is. In four extra cases per path that value is slightly wrong, late or noisy, and both controllers still arrived.
* The simulations show what happened in these cases. They are not a proof that the controllers always work.

## Try it yourself

1. Open [resumen_pareado.csv](../reference/resumen_pareado.csv) and find the row `effort_cmd` for `GravityReverse` (path B). Which controller uses less effort?
   <details><summary>Answer</summary>

   The other one, by 0.0025 %. The interval does not touch zero, so the difference is clear, and it is so small that it does not matter. *Clear* and *important* are different things.
   </details>

2. In [cumplimiento_por_bloque.csv](../reference/cumplimiento_por_bloque.csv), look at the rows `sensitivity`, where the masses are up to 30 % and the friction up to 50 % different from what the controller believes. Does one controller do better?
   <details><summary>Answer</summary>

   No. Both arrive 16 times out of 16, and both go over the speed limit twice and over the acceleration limit twice.
   </details>

You have reached the end. The [front page](../README.md) explains how to repeat the 232 simulations, and [the reproduction notes](../docs/REPRODUCTION.md) have all the details.
