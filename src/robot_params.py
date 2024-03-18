"""Robot parameters used in the sim.py module."""

import numpy as np

# Robot Param Defaults
MAX_VELOCITY = 3.0  # Units: m/s

INITIAL_STATE = np.array([[0.0], [0.0], [0.0]])  # [x, y, theta]^T. Units: [m, m, rad]^T

DECELERATION_COEFFICIENT = 1.0
"""Units: none. When robot begins to decelerate before reaching goal.
A higher value means the robot begins to decelerate sooner.
"""

POINT_DISTANCE = 0.2
"""Units: m. For point control.
Distance along robot x-axis to point used for controlling the robot.
"""

CONTROL_METHOD = "nonlinear"
"""
Determines control inputs given the robot's current state and the goal vector.

Possible control methods:
- "nonlinear": uses dot product between robot orientation and goal vector to
determine control inputs.
- "point": uses a point in front of robot to determine control inputs.
- "velocity": sets velocity to max_velocity and angular velocity to a value proportional
to difference between actual and desired heading.
"""

ANGULAR_VELOCITY_PROPORTIONAL_GAIN = 5
"""Units: none. For velocity control.
A higher value means the robot rotates more quickly towards desired heading.
"""

# Obstacle Param Defaults
INNER_R_DEFAULT = 1  # Units: m
OUTER_R_DEFAULT = 3  # Units: m
OBSTACLE_X_DEFAULT = 0  # Units: m
OBSTACLE_Y_DEFAULT = 0  # Units: m
WEIGHT_DEFAULT = 1  # Units: none
