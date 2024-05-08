"""Default simulation parameters used in the sim.py module."""

X_SCALE = (-10.0, 10.0)  # Units: m

Y_SCALE = (-10.0, 10.0)  # Units: m

SIM_DURATION = 30.0  # Units: s

SIM_TIMESTEP = 0.01  # Units: s

GRAPH_REFRESH_RATE = 10.0
"""How often the graph updates during visualization
- Units: Hz (1/s)

Due to the discrete nature of the plotter, there is a set of valid values this parameter
can be depending on the sim timestep. The value entered for GRAPH_REFRESH_RATE will be
rounded to one of these values in Robot.simulate().

For example, given a sim timestep of 0.01 s, the valid values include the following:
100 Hz (maximum frequency)
50 Hz
33.3 Hz
25 Hz
20 Hz
16.7 Hz
14.3 Hz
12.5 Hz
11.1 Hz
10 Hz

NOTE: When the frequency is too high (in this example, 33.3 Hz or faster), the graph can't plot fast
enough to visualize the robot in real-time.
"""

ROBOT_ARROW_LENGTH = 0.7  # Units: m
