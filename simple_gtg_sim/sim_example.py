"""Demonstrates the functionality of the go-to-goal simulator."""

import numpy as np

from simple_gtg_sim.gtg_sim import simulate_and_animate
from simple_gtg_sim.sim_params import (
    SimParams,
    CntrlParams,
    CntrlType,
    VectorFieldType,
    PlotParams,
    ObstacleParams,
)


def sim_example() -> None:
    """As an example, set up parameters and run the sim."""
    # Define sim parameters
    #   Set the goal position to be x=5, y=5
    goal_position = np.array([[5.0], [5.0]])
    #   Set the initial state of the robot to be x=-5, y=-5, theta=pi/4
    initial_state = np.array([[-5], [-5], [np.pi / 4]])
    #   Set the obstacle params
    obstacle_params = ObstacleParams(
        vector_field_type=VectorFieldType.RADIAL,
        inner_radius=1.0,
        outer_radius=3.0,
        weight=1.0,
    )
    #   Set the controller parameters
    cntrl_params = CntrlParams(
        cntrl_type=CntrlType.NONLINEAR,
        max_velocity=3.0,
        point_distance=0.2,
        w_prop_gain=5.0,
        v_prop_gain=1.0,
    )
    #   Set the obstacle positions
    obstacle_positions = [
        np.array([[-3.0], [-2.5]]),
        np.array([[0.0], [-2.0]]),
        np.array([[4.0], [0.0]]),
    ]
    #   Set the sim duration (seconds)
    duration = 30.0
    #   Set the sim timestep (seconds)
    timestep = 0.01

    # Load sim parameters into data struct
    sim_params = SimParams(
        goal_position=goal_position,
        initial_state=initial_state,
        obstacle_params=obstacle_params,
        cntrl_params=cntrl_params,
        obstacle_positions=obstacle_positions,
        duration=duration,
        timestep=timestep,
    )

    # Create plotting parameters
    #   Automatically set graph scale
    auto_scale = True
    #   Add 10% padding to the edges of the graph
    padding = 10.0
    #   Set the graph refresh rate (in Hz)
    refresh_rate = 10.0

    # Load plotting parameters into data struct
    plot_params = PlotParams(
        auto_scale=auto_scale, padding=padding, refresh_rate=refresh_rate
    )

    # Simulate the robot trajectory and animate the results
    simulate_and_animate(sim_params=sim_params, plot_params=plot_params)


if __name__ == "__main__":
    sim_example()
