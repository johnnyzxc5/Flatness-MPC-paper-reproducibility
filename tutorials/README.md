# How to control a robot when a motor gets weak, step by step

Three short lessons that explain the idea of the study and how to read its results. Each one starts with a question, answers it with a small Python program that you can run, and ends with something to try on your own.

| | Question | What you will see |
|---|---|---|
| 1 | [How much force does a movement need?](01-from-the-movement-to-the-force.md) | You can choose the movement first and calculate the force afterwards |
| 2 | [What if the motor is weaker than usual?](02-looking-ahead-with-a-weak-motor.md) | Knowing about the problem is not enough: sometimes you have to slow down |
| 3 | [Which controller did better, and how sure are we?](03-reading-the-results.md) | How to read 232 simulations without fooling yourself |

Lessons 1 and 2 use an arm with a single joint, because it is easier to follow. It is a teaching example and not a result of the study, which uses a robot with six joints. Lesson 3 uses the real results.

You do not need MATLAB for any of them.

## How to run them

You need Python 3.10 or newer. In the main folder of the repository, type:

```powershell
python -m pip install -r requirements.txt
python tutorials/lesson01_from_the_movement_to_the_force.py
```

Each lesson prints its results and opens its pictures. Close the pictures to finish.

## Words you will meet

| Word | What it means here |
|---|---|
| Joint | A motor and the hinge it turns |
| Torque | The twisting effort of a motor. It is measured in newton meters (N m) |
| Controller | The program that decides, many times per second, how hard each motor has to push |
| Plan | Where we want the arm to be at each instant |
| Weak motor | A motor that gives only a part of the torque that it is asked for |

The pictures are made by the lessons themselves. `python tutorials/make_images.py` draws them again. The animation of the front page is made in MATLAB with [make_gif.m](make_gif.m), which repeats one of the simulations of the study.
