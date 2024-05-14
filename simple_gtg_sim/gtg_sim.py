"""Functions for the go-to-goal simulator."""

import time as pytime

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

from simple_gtg_sim.sim_params import SimParams, CntrlType, PlotParams, VectorFieldType


def nonlinear_control(
    state: np.ndarray, goal: np.ndarray, v_prop_gain: float, w_prop_gain: float
) -> tuple[float, float]:
    """Calculate control inputs based on robot state and goal vector.

    Uses non-linear control method.

    Args:
        state: robot state [x, y, theta]^T
        goal: goal vector [x, y]T
        v_prop_gain: proportional gain for velocity
        w_prop_gain: proportional gain for angular velocity

    Returns:
        (float, float): (desired velocity (m/s), desired angular velocity (rad/s))
    """
    theta = state.item(2)
    h = np.array([[np.cos(theta)], [np.sin(theta)]])

    j_matrix = np.array([[0, -1], [1, 0]])

    vd = goal.transpose() @ h
    vd = vd.item(0) * v_prop_gain

    wd = goal.transpose() @ j_matrix @ h
    wd = wd.item(0) * w_prop_gain

    return (vd, wd)


def velocity_control(
    state: np.ndarray, goal: np.ndarray, w_prop_gain: float
) -> tuple[float, float]:
    """Calculate control inputs based on robot state and goal vector.

    Uses velocity control method.

    Args:
        state: robot state [x, y, theta]^T
        goal: goal vector [x, y]T
        w_prop_gain: proportional gain for angular velocity

    Returns:
        (float, float): (desired velocity (m/s), desired angular velocity (rad/s))
    """
    theta = state.item(2)
    theta_d = np.arctan2(goal.item(1), goal.item(0))
    theta_e_prime = theta - theta_d
    theta_e = np.arctan2(np.sin(theta_e_prime), np.cos(theta_e_prime))
    w_d: float = -(w_prop_gain * theta_e)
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
        (float, float): (desired velocity (m/s), desired angular velocity (rad/s))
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
        numpy.ndarray: next state [x, y, theta]^T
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

            # Make the obstacle vector orthogonal if swirling vector field
            if (
                sim_params.obstacle_params.vector_field_type
                == VectorFieldType.SWIRL_CCW
            ):
                j_matrix = np.array([[0, -1], [1, 0]])
                obs_vector = j_matrix @ obs_vector

            if sim_params.obstacle_params.vector_field_type == VectorFieldType.SWIRL_CW:
                j_matrix = np.array([[0, 1], [-1, 0]])
                obs_vector = j_matrix @ obs_vector

            # Add obstacle vector to goal vector
            goal_vector += obs_vector

            # Saturate the vector to magnitude of robot max velocity
            if np.linalg.norm(goal_vector) > sim_params.cntrl_params.max_velocity:
                goal_vector = goal_vector / np.linalg.norm(goal_vector)
                goal_vector *= sim_params.cntrl_params.max_velocity

    # Determine control inputs based on selected control method
    if sim_params.cntrl_params.cntrl_type == CntrlType.INPUT_OUTPUT:
        vd, wd = input_output_control(
            state=state,
            goal=goal_vector,
            point_distance=sim_params.cntrl_params.point_distance,
        )
    elif sim_params.cntrl_params.cntrl_type == CntrlType.VELOCITY:
        vd, wd = velocity_control(
            state=state,
            goal=goal_vector,
            w_prop_gain=sim_params.cntrl_params.w_prop_gain,
        )
    else:
        vd, wd = nonlinear_control(
            state=state,
            goal=goal_vector,
            v_prop_gain=sim_params.cntrl_params.v_prop_gain,
            w_prop_gain=sim_params.cntrl_params.w_prop_gain,
        )

    # Calculate derivative of state based on control inputs
    theta = state.item(2)
    derivatives = np.array([[vd * np.cos(theta)], [vd * np.sin(theta)], [wd]])

    # Euler Integrate to determine the next state
    next_state = state + derivatives * sim_params.timestep

    return next_state


def simulate(sim_params: SimParams) -> list[np.ndarray]:
    """Simulate the robot navigating to the goal given the simulation parameters

    Args:
        sim_params: simulation parameters
        sim_duration: simulation duration in seconds

    Returns:
        list[np.ndarray]: log of robot states during the simulation (list of [x, y, theta]^T)
    """
    # Start timer
    print("Starting simulation...")
    start_time = pytime.time()

    current_time = 0.0
    current_state = sim_params.initial_state

    state_log = []

    # Log initial state
    state_log.append(current_state)

    while current_time <= sim_params.duration:
        # Calculate next state
        current_state = update_state(state=current_state, sim_params=sim_params)

        # Log next state
        state_log.append(current_state)

        # Increment time
        current_time += sim_params.timestep

    # End timer
    end_time = pytime.time()
    elapsed_time = round(end_time - start_time, 3)
    print("Simulation ended. Elapsed time: " + str(elapsed_time) + " seconds.")

    return state_log


def auto_graph_scale(
    goal_position: np.ndarray,
    obstacle_positions: list[np.ndarray],
    state_log: list[np.ndarray],
    padding: float = 10.0,
) -> tuple[tuple[float, float], tuple[float, float]]:
    """Auto generates graph scale based on trajectory and robot initial position

    Args:
        goal_position: goal position [x, y]^T
        obstacle_positions: list of obstacle positions (list of [x, y]^T)
        state_log: list of robot states throughout the simulation
        (list of [x, y, theta]^T)
        padding: how much padding to add to the edges of the graph (percentage)

    Returns:
        ((float, float),(float, float)): ((min x, max x),(min y, max y)). Units: m
    """
    # Search for max and min x and y values
    all_positions: list[np.ndarray] = state_log
    for obstacle_position in obstacle_positions:
        all_positions.append(obstacle_position)
    all_positions.append(goal_position)

    max_x = all_positions[0].item(0)
    max_y = all_positions[0].item(1)
    min_x = all_positions[0].item(0)
    min_y = all_positions[0].item(1)
    for position in all_positions:
        if position.item(0) > max_x:
            max_x = position.item(0)
        if position.item(1) > max_y:
            max_y = position.item(1)
        if position.item(0) < min_x:
            min_x = position.item(0)
        if position.item(1) < min_y:
            min_y = position.item(1)

    # Make the rectangular area a square (for a realistic aspect ratio)
    delta_x = max_x - min_x
    delta_y = max_y - min_y

    if delta_x > delta_y:
        max_y += (delta_x - delta_y) / 2
        min_y -= (delta_x - delta_y) / 2
    elif delta_y > delta_x:
        max_x += (delta_y - delta_x) / 2
        min_x -= (delta_y - delta_x) / 2

    # Add padding around the square
    delta_x = max_x - min_x
    padding_amount = delta_x * (padding / 100)

    max_x += padding_amount
    min_x -= padding_amount
    max_y += padding_amount
    min_y -= padding_amount

    return ((min_x, max_x), (min_y, max_y))


def animate_plot_data(
    plot_params: PlotParams,
    sim_params: SimParams,
    state_log: list[np.ndarray],
) -> None:
    """Display a graph that plots the robot's trajectory in real time.

    Args:
        plot_params: parameters for plotting
        sim_params: simulation parameters
        state_log: list of robot states list of ([x, y, theta]^T)
    """
    print("Starting animation...")

    # Auto set graph scale if specified
    if plot_params.auto_scale:
        (x_scale, y_scale) = auto_graph_scale(
            goal_position=sim_params.goal_position,
            obstacle_positions=sim_params.obstacle_positions,
            state_log=state_log,
            padding=plot_params.padding,
        )
    else:
        x_scale = plot_params.x_scale
        y_scale = plot_params.y_scale

    # Convert refresh rate to plot skipping rate
    skipping_rate = np.rint(1 / (plot_params.refresh_rate * sim_params.timestep))
    skipping_rate = int(skipping_rate)

    # x and y values of the robot's state to be displayed on the graph
    position_values: tuple[list[float], list[float]] = ([], [])

    # Creating the initial plot
    fig = plt.figure(figsize=(10, 10))
    ax = fig.add_subplot()

    def update(frame: int, xs: list[float], ys: list[float]) -> None:
        """Incrementally plot the trajectory of the robot.

        Called over and over again until there's no more data to plot.

        Args:
            frame: indexes into the robot state log
            xs: All x values in the robot state log
            ys: All y values in the robot state log
        """
        i = skipping_rate * frame

        # Add to the robot's trajectory data
        xs.append(state_log[i].item(0))
        ys.append(state_log[i].item(1))

        # Update the robot's current position and orientation
        robot_state = state_log[i]

        # Redraw the graph using the new data
        ax.clear()
        #   Creating the plot and setting the scale and axis lables
        ax.set_xlabel("x")
        ax.set_xlim(x_scale)
        ax.set_ylabel("y")
        ax.set_ylim(y_scale)
        #   Plotting the goal point, obstacles, and robot trajectory
        ax.plot(
            sim_params.goal_position.item(0),
            sim_params.goal_position.item(1),
            marker="o",
            color="green",
            markersize=12,
        )
        ax.scatter(xs, ys)
        if len(sim_params.obstacle_positions) != 0:
            for obstacle_position in sim_params.obstacle_positions:
                ax.plot(
                    obstacle_position.item(0),
                    obstacle_position.item(1),
                    marker="o",
                    color="red",
                    markersize=10,
                )
        #   Plotting the robot's location as an arrow
        arrow_len = plot_params.robot_arrow_length
        arrow_tip_x = robot_state.item(0) + arrow_len * np.cos(robot_state.item(2))
        arrow_tip_y = robot_state.item(1) + arrow_len * np.sin(robot_state.item(2))
        ax.annotate(
            "",
            xy=(arrow_tip_x, arrow_tip_y),
            xytext=(robot_state.item(0), robot_state.item(1)),
            arrowprops={"width": 4, "headwidth": 8, "facecolor": "red"},
        )

    anim = FuncAnimation(  # pylint:disable=unused-variable
        fig,
        update,  # type: ignore[arg-type]
        frames=int((len(state_log) - 1) / skipping_rate),
        fargs=(position_values[0], position_values[1]),
        interval=sim_params.timestep * 1000 * skipping_rate,
        repeat=False,
    )
    plt.show()

    print("Animation closed.")


def simulate_and_animate(sim_params: SimParams, plot_params: PlotParams) -> None:
    """Given sim and plot parameters, run the simulation and animate the results.

    Args:
        sim_params: simulation parameters
        plot_params: plotting parameters
    """
    state_log = simulate(sim_params=sim_params)
    animate_plot_data(
        plot_params=plot_params, sim_params=sim_params, state_log=state_log
    )
