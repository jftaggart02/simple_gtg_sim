"""Functions for the go-to-goal simulator."""

import numpy as np

from sim_params import SimParams, CntrlType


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


def input_output_control(
    state: np.ndarray, goal: np.ndarray, point_distance: float
) -> tuple[float, float]:
    """Calculate control inputs based on robot state and goal vector.

    Uses input/output control method.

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


def update_state(state: np.ndarray, sim_params: SimParams) -> np.ndarray:
    """Calculate the next state timestep seconds in the future.

    Args:
        state: robot state [x, y, theta]^T
        sim_params: simulation parameters

    Returns:
        np.ndarray: next state [x, y, theta]^T
    """
    # Calculate goal vector
    robot_position = np.array([[state.item(0)], [state.item(1)]])
    goal_vector = sim_params.goal_position - robot_position

    # Normalize goal vector and scale based on max velocity
    #   and distance to goal
    goal_distance = np.linalg.norm(goal_vector)
    if goal_distance > sim_params.cntrl_params.deceleration_zone:
        goal_vector = (
            goal_vector / goal_distance
        ) * sim_params.cntrl_params.max_velocity
    else:
        goal_vector = (
            (goal_vector / goal_distance)
            * sim_params.cntrl_params.max_velocity
            * (goal_distance / sim_params.cntrl_params.deceleration_zone)
        )

    # Add obstacle vectors to goal vector
    if len(sim_params.obstacle_positions) != 0:
        for obs_position in sim_params.obstacle_positions:
            # Create obstacle vector
            obs_vector = robot_position - obs_position

            # Normalize
            obs_distance = np.linalg.norm(obs_vector)
            obs_vector = obs_vector / obs_distance

            # Scale to magnitude of max velocity and
            #   factor in obstacle weight
            obs_vector *= (
                sim_params.cntrl_params.max_velocity * sim_params.obstacle_params.weight
            )

            # Scale based on distance to goal
            if obs_distance > sim_params.obstacle_params.outer_radius:
                obs_vector = np.zeros(shape=(2, 1))
            elif (
                sim_params.obstacle_params.inner_radius
                < obs_distance
                <= sim_params.obstacle_params.outer_radius
            ):
                obs_vector *= (
                    sim_params.obstacle_params.outer_radius - obs_distance
                ) / (
                    sim_params.obstacle_params.outer_radius
                    - sim_params.obstacle_params.inner_radius
                )

            # Add obstacle vector to goal vector
            goal_vector += obs_vector

    # Determine control inputs based on selected control method
    if sim_params.cntrl_params.cntrl_type == CntrlType.INPUT_OUTPUT:
        vd, wd = input_output_control(
            state=state,
            goal=goal_vector,
            point_distance=sim_params.cntrl_params.point_distance,
        )
    elif sim_params.cntrl_params.cntrl_type == CntrlType.VELOCITY:
        vd, wd = velocity_control(
            state=state, goal=goal_vector, prop_gain=sim_params.cntrl_params.prop_gain
        )
    else:
        vd, wd = nonlinear_control(state=state, goal=goal_vector)

    # Calculate derivative of state based on control inputs
    theta = state.item(2)
    derivatives = np.array([[vd * np.cos(theta)], [vd * np.sin(theta)], [wd]])

    # Euler Integrate to determine the next state
    next_state = state + derivatives * sim_params.timestep

    return next_state


def simulate(sim_params: SimParams, sim_duration: float) -> list[np.ndarray]:
    """Simulate the robot navigating to the goal given the simulation parameters

    Args:
        sim_params: simulation parameters
        sim_duration: simulation duration in seconds

    Returns:
        list[np.ndarray]: log of robot states during the simulation (list of [x, y, theta]^T)
    """
    current_time = 0.0
    current_state = sim_params.initial_state

    state_log = []

    # Log initial state
    state_log.append(current_state)

    while current_time <= sim_duration:
        # Calculate next state
        current_state = update_state(state=current_state, sim_params=sim_params)

        # Log next state
        state_log.append(current_state)

        # Increment time
        current_time += sim_params.timestep

    return state_log
