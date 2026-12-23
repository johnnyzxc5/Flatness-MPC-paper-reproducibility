# Controlling a robot arm when a motor gets weak

A robot arm is in the middle of a movement and one of its motors loses strength. What should the program that controls it do?

![The arm moves while its second motor loses half of its strength. A chart shows the torque of that motor staying below its new limit](tutorials/images/weak_motor.gif)

*One of the simulations of the study. The second motor loses half of its strength, so the program makes a slower plan that this motor can still follow. The robot arrives half a second later than planned.*

This repository has the code of the study **Flatness-Based Predictive Control of Robotic Manipulators under Partial Actuator Degradation**, by Johnny Garcia, Nicolas Salguero, Brahim Brahmi and Naveed Iqbal. It compares two controllers for a Kinova Gen3 arm with six joints. Everything here is a simulation.

## Learn how it works

Three short [tutorials](tutorials/README.md) explain the idea with a one-joint arm, and then show how to read the results. They are small Python programs, and you do not need MATLAB.

1. [How much force does a movement need?](tutorials/01-from-the-movement-to-the-force.md)
2. [What if the motor is weaker than usual?](tutorials/02-looking-ahead-with-a-weak-motor.md)
3. [Which controller did better, and how sure are we?](tutorials/03-reading-the-results.md)

To run them, [download the repository](https://github.com/johnnyzxc5/Flatness-MPC-paper-reproducibility/archive/refs/heads/main.zip) or clone it, open a terminal in its folder, and type:

```powershell
python -m pip install -r requirements.txt
python tutorials/lesson02_looking_ahead_with_a_weak_motor.py
```

## What the study found

Both controllers look 0.3 seconds ahead and choose the best way to push. One of them, called *LTV*, uses a different approximation of the robot for each instant that it looks ahead. The other one, called *flatness*, uses only one and thinks in accelerations. They faced the same 30 random failures on two different movements:

| Flatness compared with LTV | Path A | Path B |
|---|---|---|
| Changes in the commands to the motors | 17.6 % less [17.4, 17.8] | 18.2 % less [18.0, 18.4] |
| Error of the hand while it moves | 21.4 % less [17.2, 25.1] | 31.4 % less [25.2, 37.3] |
| Error of the joints while they move | not clear: -1.4 % [-6.8, 5.2] | 10.2 % less [7.0, 13.3] |

The numbers in brackets are intervals, and [lesson 3](tutorials/03-reading-the-results.md) explains how to read them. In those 60 cases the flatness controller reached the goal every time, and the LTV one 51 times.

Some things to keep in mind:

* The hand is off by 0.10 to 0.18 mm on average with either controller, so these percentages are differences between very small numbers.
* Most of the improvement in the commands, 84 % and 88 %, happens while the robot is holding still.
* Each controller went over the acceleration limit in about one of every five random cases.
* The controller is told how much strength the motor has left. The study does not detect the failure.
* There is one robot, two movements, and always the same weak motor. Nothing here has been tested on a real robot, and the simulations are not a proof of stability.

## Repeat the study

You need MATLAB R2026a with Optimization Toolbox and Robotics System Toolbox, and Python 3.10 or newer.

First, in MATLAB, make the simulations:

```matlab
run_reproduction('smoke')     % 8 simulations, to check that everything works
run_reproduction('campaign')  % the 232 simulations of the study
```

Then, in a terminal, calculate the tables and draw the figures:

```powershell
python -m pip install -r requirements.txt
python reproduce.py check
python reproduce.py analyze
python reproduce.py figures
```

The new files go to `.runtime/` and `results/`, and nothing that is already in the repository changes. The recorded simulations of the study are not included, so you have to make them. [The reproduction notes](docs/REPRODUCTION.md) explain every step, including the additional checks and what to do if you do not use Windows.

## Where things are

| Path | Contents |
|---|---|
| `tutorials/` | The three lessons, their code and their pictures |
| `simulation/frozen/` | The original controllers and robot model, unchanged |
| `config/` | The start and the end of each movement, and the settings of the study |
| `run_reproduction.m`, `reproduce.py` | The two programs that repeat the study |
| `analysis/` | How the tables and figures are calculated |
| `reference/`, `figures/reference/` | Small tables and figures of the article, to compare with |
| `docs/` | [How to reproduce it](docs/REPRODUCTION.md), [which file makes each part of the article](docs/PAPER_MAP.md), [additional checks](docs/DIAGNOSTICS.md), [tested computers](docs/ENVIRONMENT.md), [what we checked](docs/VALIDATION.md) |
| `provenance/`, `tools/` | [Where each file comes from](provenance/README.md), and a program that checks that none has changed |

## License and citation

The code is under the [MIT License](LICENSE). The robot files belong to Kinova and keep their own license. [RIGHTS.md](RIGHTS.md) and [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) have the details. To cite this work, use [CITATION.cff](CITATION.cff).
