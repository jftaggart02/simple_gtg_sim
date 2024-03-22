"""Test code for the sim.py module."""

import numpy as np
import sim

initial_state = np.array([[-5], [-5], [np.pi / 4]])

robot = sim.Robot(initial_state=initial_state, control_method="nonlinear")

robot.set_goal(5, 5)

robot.add_obstacle(x=-3, y=-2.5)

robot.add_obstacle(x=0.0, y=-2.0)

robot.add_obstacle(x=4.0, y=0.0)


# robot.AddObstacle(x=-0.5,y=0.5)

# robot.AddObstacle(x=0.5,y=-0.5)


# robot.AddObstacle(x=0.,y=0.)

robot.simulate(sim_duration=30.0, refresh_rate=10.0)
