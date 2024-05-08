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
class CntrlParams:
    """Data struct for controller parameters.

    Attributes:
        cntrl_type: type of controller
        max_velocity: max velocity of robot in meters/second
        prop_gain: proportional gain (unitless)
        point_distance: distance (meters) to point in front of robot for input/output control
        deceleration_zone: robot begins to decelerate when within this distance (meters) of goal
    """

    cntrl_type: CntrlType
    max_velocity: float
    prop_gain: float
    point_distance: float
    deceleration_zone: float


@dataclass
class ObstacleParams:
    """Data struct for obstacle parameters

    Attributes:
        inner_radius: inner radius of obstacle in meters
        outer_radius: outer radius of obstacle in meters
        weight: obstacle vectors are scaled by this much
    """

    inner_radius: float
    outer_radius: float
    weight: float


@dataclass
class SimParams:
    """Data struct for simulation parameters

    Attributes:
        goal_position: position of goal [x, y]^T
        timestep: timestep of simulation in seconds
        initial_state: initial state of robot [x, y, theta]^T
        obstacle_params: obstacle parameters
        cntrl_params: controller parameters
        obstacle_positions: positions of obstacles to avoid (list of [x, y]^T)
    """

    goal_position: np.ndarray
    timestep: float
    initial_state: np.ndarray
    obstacle_params: ObstacleParams
    cntrl_params: CntrlParams
    obstacle_positions: list[np.ndarray]


@dataclass
class PlotParams:
    """Data struct for plotting parameters"""

    x_scale: tuple[float, float] = (-10.0, 10.0)
    y_scale: tuple[float, float] = (-10.0, 10.0)
    refresh_rate: float = 10.0
    robot_arrow_length: float = 0.7
