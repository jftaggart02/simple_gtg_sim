"""Demonstrates the functionality of the go-to-goal simulator."""

import numpy as np

from gtg_sim import simulate_and_animate
from src.sim_params import SimParams, CntrlParams, CntrlType, PlotParams, ObstacleParams

# Define sim parameters
goal_position = np.array([[5.0], [5.0]])
initial_state = np.array([[-5], [-5], [np.pi / 4]])
obstacle_params = ObstacleParams()
cntrl_params = CntrlParams(cntrl_type=CntrlType.NONLINEAR)
obstacle_positions = [
    np.array([[-3.0], [-2.5]]),
    np.array([[0.0], [-2.0]]),
    np.array([[4.0], [0.0]]),
]
DURATION = 30.0

# Load sim parameters into data struct
sim_params = SimParams(
    goal_position=goal_position,
    initial_state=initial_state,
    obstacle_params=ObstacleParams,
    cntrl_params=cntrl_params,
    obstacle_positions=obstacle_positions,
    duration=DURATION,
)

# Create plotting parameters
plot_params = PlotParams()

# Simulate the robot trajectory and animate the results
simulate_and_animate(sim_params=sim_params, plot_params=plot_params)
