"""Robot parameters used in the sim.py module."""

import numpy as np

# Robot Param Defaults
MAX_VELOCITY = 3.0  # Units: m/s

INITIAL_STATE = np.array([[0.0], [0.0], [0.0]])  # [x, y, theta]^T. Units: [m, m, rad]^T

SIGMA = 1
"""Units: none. When robot begins to decelerate before reaching goal.
Higher value means it decelerates sooner
"""

EPSILON = 0.2  # Units: m. For point control

CONTROL_METHOD = "nonlinear"

K = 5  # Units: none. For velocity control

# Obstacle Param Defaults
INNER_R_DEFAULT = 1  # Units: m
OUTER_R_DEFAULT = 3  # Units: m
OBSTACLE_X_DEFAULT = 0  # Units: m
OBSTACLE_Y_DEFAULT = 0  # Units: m
WEIGHT_DEFAULT = 1  # Units: none
