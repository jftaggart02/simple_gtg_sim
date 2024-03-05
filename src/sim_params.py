"""Default imulation parameters used in the sim.py module."""

X_SCALE = (-10.0, 10.0)  # Units: m

Y_SCALE = (-10.0, 10.0)  # Units: m

SIM_DURATION = 30.0  # Units: s

SIM_TIMESTEP = 0.01  # Units: s

GRAPH_REFRESH_RATE = 10
""" Units: none. Graph skips graph_refresh_rate entries
in state log array every time it refreshes.
"""

ROBOT_ARROW_LENGTH = 0.7  # Units: m
