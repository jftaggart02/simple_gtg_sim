"""Demonstrates the functionality of the go-to-goal simulator."""

import numpy as np

from gtg_sim import simulate_and_animate
from sim_params import SimParams, CntrlParams, CntrlType, PlotParams, ObstacleParams

# Define sim parameters
#   Set the goal position to be x=5, y=5
goal_position = np.array([[5.0], [5.0]])
#   Set the initial state of the robot to be x=-5, y=-5, theta=pi/4
initial_state = np.array([[-5], [-5], [np.pi / 4]])
#   Set the obstacle params
obstacle_params = ObstacleParams(inner_radius=1.0, outer_radius=3.0, weight=1.0)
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
DURATION = 30.0
#   Set the sim timestep (seconds)
TIMESTEP = 0.01

# Load sim parameters into data struct
sim_params = SimParams(
    goal_position=goal_position,
    initial_state=initial_state,
    obstacle_params=ObstacleParams,
    cntrl_params=cntrl_params,
    obstacle_positions=obstacle_positions,
    duration=DURATION,
    timestep=TIMESTEP,
)

# Create plotting parameters
#   Set the scale (max and min x and y values to be displayed on the graph)
x_scale = (-10, 10)
y_scale = (-10, 10)
#   Set the graph refresh rate (in Hz)
REFRESH_RATE = 10.0

# Load plotting parameters into data struct
plot_params = PlotParams(x_scale=x_scale, y_scale=y_scale, refresh_rate=REFRESH_RATE)

# Simulate the robot trajectory and animate the results
simulate_and_animate(sim_params=sim_params, plot_params=plot_params)
