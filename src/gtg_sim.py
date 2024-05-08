"""Functions for the go-to-goal simulator."""

import numpy as np


def nonlinear_control(state: np.ndarray, goal: np.ndarray) -> tuple[float, float]:
    """Calculate control inputs based on robot state and goal vector.

    Uses non-linear control method.

    Args:
        state: robot state [x, y, theta]^T
        goal: goal vector [x, y]T

    Returns:
        (float, float): desired velocity (m/s), desired angular velocity (rad/s)
    """
    theta = state.item(2)
    h = np.array([[np.cos(theta)], [np.sin(theta)]])

    j_matrix = np.array([[0, -1], [1, 0]])

    vd = goal.transpose() @ h
    vd = vd.item(0)

    wd = goal.transpose() @ j_matrix @ h
    wd = wd.item(0)

    return (vd, wd)


def velocity_control(
    state: np.ndarray, goal: np.ndarray, prop_gain: float
) -> tuple[float, float]:
    """Calculate control inputs based on robot state and goal vector.

    Uses velocity control method.

    Args:
        state: robot state [x, y, theta]^T
        goal: goal vector [x, y]T
        prop_gain: proportional gain of controller

    Returns:
        (float, float): desired velocity (m/s), desired angular velocity (rad/s)
    """
    theta = state.item(2)
    theta_d = np.arctan2(goal.item(1), goal.item(0))
    theta_e_prime = theta - theta_d
    theta_e = np.arctan2(np.sin(theta_e_prime), np.cos(theta_e_prime))
    w_d: float = -(prop_gain * theta_e)
    v_d: float = float(np.linalg.norm(goal))

    return (v_d, w_d)


def point_control(
    state: np.ndarray, goal: np.ndarray, point_distance: float
) -> tuple[float, float]:
    """Calculate control inputs based on robot state and goal vector.

    Uses point control method.

    Args:
        state: robot state [x, y, theta]^T
        goal: goal vector [x, y]T
        point_distance: distance (meters) from center vehicle to point that is controlled

    Returns:
        (float, float): desired velocity (m/s), desired angular velocity (rad/s)
    """
    theta = state.item(2)
    r00 = np.cos(theta)
    r01 = np.sin(theta)
    r10 = -(1 / point_distance) * np.sin(theta)
    r11 = (1 / point_distance) * np.cos(theta)
    r_e_inv = np.array([[r00, r01], [r10, r11]])

    v_w = r_e_inv @ goal
    vd = v_w.item(0)
    wd = v_w.item(1)
    return (vd, wd)
