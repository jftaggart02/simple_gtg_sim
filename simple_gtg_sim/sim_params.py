"""Definition of sim parameters data structs"""

from enum import Enum
from dataclasses import dataclass

import numpy as np


class CntrlType(Enum):
    """Enum for go-to-goal controller type.

    Attributes:
        INPUT_OUTPUT(int): represents input/output controller type
        VELOCITY(int): represents velocity controller type
        NONLINEAR(int): represents nonlinear controller type
    """

    INPUT_OUTPUT = 1
    VELOCITY = 2
    NONLINEAR = 3


class VectorFieldType(Enum):
    """Enum for obstacle vector field type.

    Attributes:
        RADIAL(int): represents radial vector field
        SWIRL_CW(int): represents clockwise swirl vector field
        SWIRL_CCW(int): represents counter-clockwise swirl vector field
    """

    RADIAL = 1
    SWIRL_CW = 2
    SWIRL_CCW = 3


@dataclass
class CntrlParams:
    """Data struct for controller parameters.

    Attributes:
        cntrl_type(CntrlType): type of controller
        max_velocity(float): max velocity of robot in meters/second
        v_prop_gain(float): proportional gain for velocity (unitless)
        w_prop_gain(float): proportional gain for angular velocity (unitless)
        point_distance(float): distance (meters) to point in front of robot for input/output control
        deceleration_zone(float): robot begins to decelerate when within this distance (meters) of
        goal
    """

    cntrl_type: CntrlType
    max_velocity: float = 3.0
    v_prop_gain: float = 1.0
    w_prop_gain: float = 5.0
    point_distance: float = 0.2
    deceleration_zone: float = 1.0


@dataclass
class ObstacleParams:
    """Data struct for obstacle parameters

    Attributes:
        vector_field_type(VectorFieldType): type of vector field for obstacle avoidance
            1 = radial
            2 = swirl
        inner_radius(float): inner radius of obstacle in meters
        outer_radius(float): outer radius of obstacle in meters
        weight(float): obstacle vectors are scaled by this much
    """

    vector_field_type: VectorFieldType
    inner_radius: float = 1.0
    outer_radius: float = 3.0
    weight: float = 1.0


@dataclass
class SimParams:
    """Data struct for simulation parameters

    Attributes:
        goal_position(ndarray): position of goal [x, y]^T
        obstacle_params(ObstacleParams): obstacle parameters
        obstacle_positions(list[ndarray]): positions of obstacles to avoid (list of [x, y]^T)
        cntrl_params(CntrlParams): controller parameters
        duration(float): duration of simulation in seconds
        initial_state(ndarray): initial state of robot [x, y, theta]^T
        timestep(float): timestep of simulation in seconds
    """

    goal_position: np.ndarray
    obstacle_params: ObstacleParams
    obstacle_positions: list[np.ndarray]
    cntrl_params: CntrlParams
    duration: float
    initial_state: np.ndarray
    timestep: float = 0.01


@dataclass
class PlotParams:
    """Data struct for plotting parameters

    Attributes:
        auto_scale(bool): if true, graph scale is set automatically
        padding(float): if auto_scale is True, amount of empty space around the edges of the graph
        (percent of total graph width)
        x_scale(tuple[float, float]): (min, max) x values of the graph (meters)
        y_scale(tuple[float, float]): (min, max) y values of the graph (meters)
        refresh_rate(float): graph refresh rate (Hz)
        robot_arrow_length(float): length of robot arrow (meters)
    """

    auto_scale: bool = True
    padding: float = 10.0
    x_scale: tuple[float, float] = (-10.0, 10.0)
    y_scale: tuple[float, float] = (-10.0, 10.0)
    refresh_rate: float = 10.0
    robot_arrow_length: float = 0.7
