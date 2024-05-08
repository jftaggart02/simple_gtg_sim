"""Definition of sim parameters data structs"""

from enum import Enum
from dataclasses import dataclass

import numpy as np


class CntrlType(Enum):
    """Enum for go-to-goal controller type"""

    INPUT_OUTPUT = 1
    VELOCITY = 2
    NONLINEAR = 3


@dataclass
class CntrlParams():
    """Data struct for controller parameters"""

    prop_gain: float
    point_distance: float
    deceleration_zone: float


@dataclass
class ObstacleParams():
    """Data struct for obstacle parameters"""

    inner_radius: float
    outer_radius: float
    weight: float


@dataclass
class SimParams():
    """Data struct for simulation parameters"""

    max_velocity: float
    timestep: float
    initial_state: np.ndarray
    obstacle_params: ObstacleParams
    cntrl_params: CntrlParams
    obstacle_positions: list[np.ndarray]