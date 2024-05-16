# Simple Go-to-goal Sim

This package simulates a robot navigating to a goal point and avoiding obstacles. The sim uses radial vector fields and a unicycle model for the robot.

## Contents
- [Installation](#installation)
- [GUI Instructions](#gui-instructions)
- [A Note on Controller Parameters](#a-note-on-controller-parameters)

## Installation

1. Download the code
```
git clone https://gitlab.com/utahstate/droge-robotics/sandbox/josh-taggart/simple_gtg_sim.git
```
2. Create Python virtual environment
```
cd simple_gtg_sim
python3 -m venv venv
```
3. Activate virtual environment
```
. ./venv/bin/activate
```
4. Install the package
```
pip install .
```
5. Run sample code. If the package installed properly, a graph will pop up and animate a robot navigating to a goal while avoiding obstacles.
```
gtg-sim-example
```

## GUI Instructions

1. Follow the installation instructions above.
2. Within the virtual environment, run the following command
```
gtg-sim-gui
```
3. Change the parameters as desired, then click "Run sim!"
4. Make sure to close out of the graph window before running the sim again.

## A Note on Controller Parameters

Input/output Control: 
- The parameter that applies is **point distance**
- A shorter point distance improves rate of turn, which improves obstacle avoidance and convergence to goal

Velocity Control:
- The parameter that applies is **angular velocity proportional gain**
- A higher gain improves rate of turn, which improves obstacle avoidance and convergence to goal
- If the gain is set too low, the robot may get stuck in an orbit around the goal

Nonlinear Control:
- The parameters that apply are **angular velocity proportional gain** and **velocity proportional gain**
- A higher angular velocity gain improves rate of turn, which improves obstacle avoidance and convergence to goal
- Velocity proportional gain simply scales the robot velocity. Setting this parameter to 2 makes the robot move twice as fast.
