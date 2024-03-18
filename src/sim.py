"""Simulates a robot navigating to a goal and avoiding obstacles.

Uses radial vector fields and basic control methods:
- Nonlinear
- Point
- Velocity
"""

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import numpy as np
import numpy.typing as npt
import sim_params
import robot_params


def round_to_int(value: float) -> int:
    """Round a positive float to the nearest int.

    Args:
    - value: float value to round

    Returns:
    - rounded integer value
    """
    rounding_cutoff = 0.5

    # If value is positive
    if value >= 0.0:

        # If value is greater than 1
        if value > 1.0:

            # If decimal is greater than 0.5, round up
            if value % int(value) >= rounding_cutoff:
                return int(value) + 1

            # Else if decimal is less than 0.5, round down
            return int(value)

        # Else if value is less than 1

        # If value is greater than 0.5, round up
        if value >= rounding_cutoff:
            return 1

        # Else if value is less than 0.5, round down
        return 0

    # Else if value is negative
    print("Error in round_to_int: negative value.")
    return 0


class RobotState:
    """Data struct for robot state."""

    def __init__(self, state: npt.NDArray[np.float64] = np.zeros((3, 1))) -> None:
        """Initialize robot state data.

        Args:
        - state: numpy column vector of the form [x, y, theta]^T
        """
        self.x = state.item(0)
        self.y = state.item(1)
        self.theta = state.item(2)

    def position_vector(self) -> npt.NDArray[np.float64]:
        """Return a column vector containing only x and y coordinates.

        Args:
        - None

        Returns:
        - Numpy array of the form [x, y]^T
        """
        return np.array([[self.x], [self.y]])

    def to_vector(self) -> npt.NDArray[np.float64]:
        """Return a column vector with robot state data.

        Args:
        - None

        Returns:
        - Numpy array of the form [x, y, theta]^T
        """
        return np.array([[self.x], [self.y], [self.theta]])

    def set_state(self, state: npt.NDArray[np.float64] = np.zeros((3, 1))) -> None:
        """Populate struct data with data from numpy array.

        Args:
        - state: numpy array of the form [x, y, theta]^T

        Returns:
        - Nothing
        """
        self.x = state.item(0)
        self.y = state.item(1)
        self.theta = state.item(2)


class RobotDerivatives:
    """Data struct for derivative of robot state."""

    def __init__(self, derivatives: npt.NDArray[np.float64] = np.zeros((3, 1))) -> None:
        """Initialize robot derivatives.

        Args:
        - derivatives: numpy column vector of the form
            [x_dot, y_dot, theta_dot]^T
        """
        self.x_dot = derivatives.item(0)
        self.y_dot = derivatives.item(1)
        self.theta_dot = derivatives.item(2)

    def to_vector(self) -> npt.NDArray[np.float64]:
        """Return a column vector containing robot state derivatives.

        Args:
        - None

        Returns:
        - Numpy array of the form [x_dot, y_dot, theta_dot]^T
        """
        return np.array([[self.x_dot], [self.y_dot], [self.theta_dot]])

    def set_values(
        self, derivatives: npt.NDArray[np.float64] = np.zeros((3, 1))
    ) -> None:
        """Populate struct data with data from numpy array.

        Args:
        - state: numpy array [x_dot, y_dot, theta_dot]^T

        Returns:
        - Nothing
        """
        self.x_dot = derivatives.item(0)
        self.y_dot = derivatives.item(1)
        self.theta_dot = derivatives.item(2)


class Obstacle:
    """Data struct for obstacle parameters."""

    def __init__(
        self,
        x: float = robot_params.OBSTACLE_X_DEFAULT,
        y: float = robot_params.OBSTACLE_Y_DEFAULT,
        inner_r: float = robot_params.INNER_R_DEFAULT,
        outer_r: float = robot_params.OUTER_R_DEFAULT,
        weight: float = robot_params.WEIGHT_DEFAULT,
    ) -> None:
        """Initialize obstacle parameters.

        Args:
        - x: obstacle x position
        - y: obstacle y position
        - inner_r: inner radius of obstacle
        - outer_r: outer radius of obstacle
        - weight: weight of obstacle
            - The obstacle avoidance vector is scaled by this amount.
        """
        self.x = x
        self.y = y
        self.inner_r = inner_r
        self.outer_r = outer_r
        self.weight = weight

    def set_position(self, x: float, y: float) -> None:
        """Set position of obstacle.

        Args:
        - x: x-position of obstacle
        - y: y-position of obstacle

        Returns:
        - Nothing
        """
        self.x = x
        self.y = y

    def set_parameters(self, inner_r: float, outer_r: float, weight: float) -> None:
        """Set obstacle parameters.

        Args:
        - inner_r: inner radius of obstacle
        - outer_r: outer radius of obstacle
        - weight: weight of obstacle
            - The obstacle avoidance vector is scaled by this amount.

        Returns:
        - Nothing
        """
        self.inner_r = inner_r
        self.outer_r = outer_r
        self.weight = weight


class Robot:
    """Simulate a robot navigating to a goal and avoiding obstacles."""

    def __init__(
        self,
        max_velocity: float = robot_params.MAX_VELOCITY,
        initial_state: npt.NDArray[np.float64] = robot_params.INITIAL_STATE,
        derivatives: RobotDerivatives = RobotDerivatives(),
        point_distance: float = robot_params.POINT_DISTANCE,
        control_method: str = robot_params.CONTROL_METHOD,
        w_prop_gain: float = robot_params.ANGULAR_VELOCITY_PROPORTIONAL_GAIN,
    ) -> None:
        """Initialize robot state, derivatives, and parameters.

        Args:
        - max_velocity: max velocity of robot
            - Units: m/s
        - initial_state: numpy array [x, y, theta]^T
            - Units: [m, m, rad]^T
        - derivatives: numpy array [x_dot, y_dot, theta_dot]^T
            - Units: [m/s, m/s, rad/s]^T
        - point_distance: parameter for point control
            - Distance along robot x-axis to point used for controlling the robot
            - Units: m
        - control_method: indicates which control method should be used
            - can be "point", "velocity", or "nonlinear"
        - w_prop_gain: parameter for velocity control
            - A higher value means the robot rotates more quickly towards desired heading
            - Units: none
        """
        # Initialize state and derivatives
        self.state = RobotState(state=initial_state)
        self.derivatives = derivatives

        # Initialize goal point and obstacles
        self.goal_point = np.array([[0.0], [0.0]])
        self.obstacles: list[Obstacle] = []

        # Initial parameters for control methods
        self.max_velocity = max_velocity
        self.epsilon = point_distance
        self.k = w_prop_gain

        # Log initial state
        self.state_log_x = [self.state.x]
        self.state_log_y = [self.state.y]
        self.state_log_theta = [self.state.theta]

        # Only allows a valid control method to be selected.
        self.control_methods = {"point": 0, "nonlinear": 1, "velocity": 2}
        valid_method = False
        for key, value in self.control_methods.items():
            if key == control_method:
                valid_method = True
                self.control_method = value
        if not valid_method:
            print("Invalid control method. Defaulting to nonlinear.")
            self.control_method = self.control_methods["nonlinear"]

    def set_goal(self, x: float, y: float) -> None:
        """Set the x and y coordinates of robot goal.

        Args:
        - x: x-position of goal
            - Units: m
        - y: y-position of goal
            - Units: m

        Returns:
        - Nothing
        """
        self.goal_point[0, 0] = x
        self.goal_point[1, 0] = y
        print(
            "Goal point set (x, y): ("
            + str(self.goal_point[0, 0])
            + ", "
            + str(self.goal_point[1, 0])
            + ")"
        )

    def add_obstacle(
        self,
        x: float = robot_params.OBSTACLE_X_DEFAULT,
        y: float = robot_params.OBSTACLE_Y_DEFAULT,
        inner_r: float = robot_params.INNER_R_DEFAULT,
        outer_r: float = robot_params.OUTER_R_DEFAULT,
        weight: float = robot_params.WEIGHT_DEFAULT,
    ) -> None:
        """Add an obstacle at (x, y) that the robot tries to avoid.

        Args:
        - x: x-position of obstacle
            - Units: m
        - y: y-position of obstacle
            - Units: m
        - inner-r: radius of obstacle
            - Units: m
        - outer-r: radius of obstacle avoidance.
            - When robot is outside outer-r, robot ignores obstacle
            - Units: m
        - weight: amount the obstacle vector is scaled by
            - Units: none

        Returns:
        - Nothing
        """
        obstacle = Obstacle(x=x, y=y, inner_r=inner_r, outer_r=outer_r, weight=weight)
        self.obstacles.append(obstacle)
        print("Added obstacle at (" + str(obstacle.x) + ", " + str(obstacle.y) + ").")

    def nonlinear_control(self, goal: npt.NDArray[np.float64]) -> tuple[float, float]:
        """Calculate control inputs based on given goal vector.

        Uses non-linear control method.

        Args:
        - goal: goal vector = [x, y]T
            - Units: [m, m]^T

        Returns:
        - Tuple containing control inputs (vd, wd)
            - vd = desired velocity in m/s
            - wd = desired angular velocity in rad/s
        """
        h = np.array([[np.cos(self.state.theta)], [np.sin(self.state.theta)]])

        j_matrix = np.array([[0, -1], [1, 0]])

        vd = goal.transpose() @ h
        vd = vd.item(0)

        wd = goal.transpose() @ j_matrix @ h
        wd = wd.item(0)

        return (vd, wd)

    def velocity_control(self, goal: npt.NDArray[np.float64]) -> tuple[float, float]:
        """Calculate control inputs based on given goal vector.

        Uses velocity control method.

        Args:
        - goal: goal vector = [x, y]T
            - Units: [m, m]^T

        Returns:
        - Tuple containing control inputs (vd, wd)
            - vd = desired velocity in m/s
            - wd = desired angular velocity in rad/s
        """
        theta_d = np.arctan2(goal.item(1), goal.item(0))
        theta_e_prime = self.state.theta - theta_d
        theta_e = np.arctan2(np.sin(theta_e_prime), np.cos(theta_e_prime))
        w_d: float = -(self.k * theta_e)
        v_d: float = float(np.linalg.norm(goal))

        return (v_d, w_d)

    def point_control(self, goal: npt.NDArray[np.float64]) -> tuple[float, float]:
        """Calculate control inputs based on given goal vector.

        Uses point control method.

        Args:
        - goal: goal vector = [x, y]T
            - Units: [m, m]^T

        Returns:
        - Tuple containing control inputs (vd, wd)
            - vd = desired velocity in m/s
            - wd = desired angular velocity in rad/s
        """
        r00 = np.cos(self.state.theta)
        r01 = np.sin(self.state.theta)
        r10 = -(1 / self.epsilon) * np.sin(self.state.theta)
        r11 = (1 / self.epsilon) * np.cos(self.state.theta)
        r_e_inv = np.array([[r00, r01], [r10, r11]])

        v_w = r_e_inv @ goal
        vd = v_w.item(0)
        wd = v_w.item(1)
        return (vd, wd)

    def update_state(self, timestep: float) -> None:
        """Calculate the next state timestep seconds in the future.

        Args:
        - timestep: timestep for euler integration
            - Units: s

        Returns:
        - Nothing
        """
        # 1. Calculate goal vector
        position = self.state.position_vector()
        goal = self.goal_point - position

        # Normalize goal vector and scale based on max velocity
        #   and distance to goal
        distance = np.linalg.norm(goal)
        sigma = robot_params.DECELERATION_COEFFICIENT
        goal = (
            (goal / distance)
            * self.max_velocity
            * (1 - np.exp(-(distance**2) / sigma**2))
        )

        # 2. Add obstacle vectors to goal vector
        if len(self.obstacles) != 0:
            for obstacle in self.obstacles:
                # Create obstacle vector
                obs_position = np.array([[obstacle.x], [obstacle.y]])
                obs_vector = position - obs_position

                # Normalize
                obs_distance = np.linalg.norm(obs_vector)
                obs_vector = obs_vector / obs_distance

                # Scale to magnitude of max velocity and
                #   factor in obstacle weight
                obs_vector *= self.max_velocity * obstacle.weight

                # Scale based on distance to goal
                if obs_distance > obstacle.outer_r:
                    obs_vector = np.zeros(shape=(2, 1))
                elif obstacle.inner_r < obs_distance <= obstacle.outer_r:
                    obs_vector *= (obstacle.outer_r - obs_distance) / (
                        obstacle.outer_r - obstacle.inner_r
                    )

                # Add obstacle vector to goal vector
                goal += obs_vector

        # 3. Determine control inputs based on selected control method
        if self.control_method == self.control_methods["point"]:
            vd, wd = self.point_control(goal)
        elif self.control_method == self.control_methods["nonlinear"]:
            vd, wd = self.nonlinear_control(goal)
        elif self.control_method == self.control_methods["velocity"]:
            vd, wd = self.velocity_control(goal)

        # 4. Calculate derivative of state based on control inputs
        self.derivatives.x_dot = vd * np.cos(self.state.theta)
        self.derivatives.y_dot = vd * np.sin(self.state.theta)
        self.derivatives.theta_dot = wd

        # 5. Euler Integrate to determine the next state
        state = self.state.to_vector()
        derivatives = self.derivatives.to_vector()
        state = state + derivatives * timestep
        self.state.set_state(state=state)

        # 6. Log next state
        self.state_log_x.append(self.state.x)
        self.state_log_y.append(self.state.y)
        self.state_log_theta.append(self.state.theta)

    def animate_plot_data(self, timestep: float, skipping_rate: int) -> None:
        """Display a graph that plots the robot's trajectory in real time.

        Args:
        - timestep: simulation timestep
            - Units: s
        - skipping_rate: how often graph skips entries in state log
            - Units: none
                - 1: doesn't skip any entries
                - 2: logs 1, skips 1
                - 3: logs 1, skips 2
                - x: logs 1, skips x-1

        Returns:
        - Nothing
        """
        # Parameters
        x_scale = sim_params.X_SCALE
        y_scale = sim_params.Y_SCALE

        # x and y values of the robot's state to be displayed on the graph
        position_values: tuple[list[float], list[float]] = ([], [])

        # Robot's initial position
        robot_state = RobotState(
            state=np.array(
                [
                    [self.state_log_x[0]],
                    [self.state_log_y[0]],
                    [self.state_log_theta[0]],
                ]
            )
        )

        # Creating the initial plot
        fig = plt.figure(figsize=(10, 10))
        ax = fig.add_subplot()

        def update(frame: int, xs: list[float], ys: list[float]) -> None:
            """Incrementally plot the trajectory of the robot.

            Called over and over again until there's no more data to plot
            """
            i = skipping_rate * frame

            # Add to the robot's trajectory data
            xs.append(self.state_log_x[i])
            ys.append(self.state_log_y[i])

            # Update the robot's current position and orientation
            new_state = np.array(
                [
                    [self.state_log_x[i]],
                    [self.state_log_y[i]],
                    [self.state_log_theta[i]],
                ]
            )
            robot_state.set_state(state=new_state)

            # Redraw the graph using the new data
            ax.clear()
            #   Creating the plot and setting the scale and axis lables
            ax.set_xlabel("x")
            ax.set_xlim(x_scale)
            ax.set_ylabel("y")
            ax.set_ylim(y_scale)
            #   Plotting the goal point, obstacles, and robot trajectory
            ax.plot(
                self.goal_point[0, 0],
                self.goal_point[1, 0],
                marker="o",
                color="green",
                markersize=12,
            )
            ax.scatter(xs, ys)
            if len(self.obstacles) != 0:
                for obstacle in self.obstacles:
                    ax.plot(
                        obstacle.x, obstacle.y, marker="o", color="red", markersize=10
                    )
            #   Plotting the robot's location as an arrow
            arrow_len = sim_params.ROBOT_ARROW_LENGTH
            arrow_tip_x = robot_state.x + arrow_len * np.cos(robot_state.theta)
            arrow_tip_y = robot_state.y + arrow_len * np.sin(robot_state.theta)
            ax.annotate(
                "",
                xy=(arrow_tip_x, arrow_tip_y),
                xytext=(robot_state.x, robot_state.y),
                arrowprops={"width": 4, "headwidth": 8, "facecolor": "red"},
            )

        anim = FuncAnimation(  # pylint:disable=unused-variable
            fig,
            update,  # type: ignore[arg-type]
            frames=int((len(self.state_log_x) - 1) / skipping_rate),
            fargs=(position_values[0], position_values[1]),
            interval=timestep * 1000 * skipping_rate,
            repeat=False,
        )
        plt.show()

    def simulate(
        self,
        sim_timestep: float = sim_params.SIM_TIMESTEP,
        sim_duration: float = sim_params.SIM_DURATION,
        refresh_rate: float = sim_params.GRAPH_REFRESH_RATE,
    ) -> None:
        """Simulate robot trajectory and display results in real time.

        First, update the robot's state every sim_timestep seconds and log it.
        Then, display the robot's trajectory in real-time.

        Args:
        - sim_timestep: simulation timestep in seconds
        - sim_duration: duration of simulation in seconds
        - refresh_rate: float - how often graph refreshes (in Hz) during visualization

        Returns:
        - Nothing.
        """
        print("Starting simulation...")

        time_elapsed = 0.0

        while time_elapsed < sim_duration:
            time_elapsed += sim_timestep
            self.update_state(sim_timestep)

        # Convert refresh rate to an int usable by self.animate_plot_data
        skipping_rate: int = round_to_int(1 / (refresh_rate * sim_timestep))

        self.animate_plot_data(timestep=sim_timestep, skipping_rate=skipping_rate)

        print("Simulation complete.")
