"""Runs a GUI for the Trajectory Simulator."""

import tkinter as tk

import numpy as np

from simple_gtg_sim.gtg_sim import simulate_and_animate
from simple_gtg_sim.sim_params import (
    SimParams,
    CntrlParams,
    CntrlType,
    PlotParams,
    ObstacleParams,
    VectorFieldType,
)


TITLE_FONT = ("Helvetica", 12, "bold")


def create_entry_column(
    master: tk.Tk,
    label_list: list[str],
    entry_width: int,
    default_values: list[float],
) -> tuple[tk.Frame, list[tk.Entry]]:
    """Create a column of labelled entries.

    Args:
        master: the master frame or window
        label_list: a list of strings for the label text
        entry_width: width (characters) of entries
        default_values: default values for entries

    Returns:
        tuple[tkinter.Frame, list[tkinter.Label]]: (created frame, list of entry objects)
    """
    # Create the frame in which the labels will live
    frame = tk.Frame(master=master)

    entry_list = []

    index = 0
    for label_text in label_list:
        # Create the label
        tk_label = tk.Label(master=frame, text=label_text)

        # Create the entry
        entry = tk.Entry(master=frame, width=entry_width)
        entry.insert(0, default_values[index])

        # Place the label and the entry on the same row within the frame
        tk_label.grid(row=index, column=0, sticky="w")
        entry.grid(row=index, column=1, sticky="w")

        # Add the entry to the list
        entry_list.append(entry)
        index += 1

    return (frame, entry_list)


def create_entry_column_with_title(
    master: tk.Tk,
    entry_width: int,
    entry_labels: list[str],
    entry_defaults: list[any],
    title: str,
) -> tuple[tk.Frame, list[tk.Entry]]:
    """Create a column of labelled entries with a title at the top.

    Args:
        master: master frame or window
        entry_width: width of each entry
        entry_labels: labels to go next to each entry
        entry_defaults: default values for each entry

    Returns:
        tuple[tk.Frame, list[tk.Entry]]: (frame in which the elements reside, list of entry objects)
    """
    outer_frame = tk.Frame(master=master)

    #   Title for the entry column
    entry_column_title = tk.Label(master=outer_frame, text=title, font=TITLE_FONT)

    #   Create a column of entries
    (entry_frame, entry_objects) = create_entry_column(
        master=outer_frame,
        label_list=entry_labels,
        entry_width=entry_width,
        default_values=entry_defaults,
    )

    #   Organize the elements
    entry_column_title.grid(row=0, column=0, sticky="w")
    entry_frame.grid(row=1, column=0, sticky="w")

    return (outer_frame, entry_objects)


def get_entry_values(entry_list: list[tk.Entry]) -> list[float]:
    """Get the float values of the entry objects in the list.

    Args:
        entry_list: a list of entry objects

    Returns:
        list[float]: the float values of the entry objects in a list
    """
    value_list: list[float] = []
    for entry in entry_list:
        value_list.append(float(entry.get()))

    return value_list


def add_obstacle(
    obstacle_entry_list: list[tk.Entry], display_text: tk.Text
) -> np.ndarray:
    """Extracts the x and y coordinates from entry wigets, inserts them into a text widget, and
    returns a numpy array containing the x and y coordinates.

    Args:
        obstacle_entry_list: A list of entry widgets for the x and y
        coordinates of the obstacle
        display_text: A text widget in which to insert the coordinates of the
        object added

    Returns:
        numpy.ndarray: The coordinates of the object [x, y]^T
    """
    # Extract the float values from the entry widgets
    entry_values = get_entry_values(entry_list=obstacle_entry_list)
    obstacle_x = entry_values[0]
    obstacle_y = entry_values[1]

    # Place the float values in a string
    obstacle_text = "\n(" + str(obstacle_x) + ", " + str(obstacle_y) + ")"

    # Insert the string into the text widget
    display_text["state"] = "normal"
    display_text.insert(index="end", chars=obstacle_text)
    display_text["state"] = "disabled"

    # Return a numpy array containing the coordinates
    return np.array([[obstacle_x], [obstacle_y]])


def clear_obstacles(
    obstacle_positions: list[np.ndarray], display_text: tk.Text
) -> None:
    """Clear the given array and text widget.

    Args:
        obstacle_positions: list of obstacle positions [x, y]^T to clear
        display_text: text widget to clear

    Returns:
        Nothing
    """
    obstacle_positions.clear()

    display_text["state"] = "normal"
    display_text.delete("1.0", "end")
    display_text.insert("1.0", "Obstacles:")
    display_text["state"] = "disabled"


def run_sim_from_gui(  # pylint:disable=too-many-arguments, too-many-locals
    cntrl_param_entries: list[tk.Entry],
    sim_param_entries: list[tk.Entry],
    plot_param_entries: list[tk.Entry],
    obstacle_param_entries: list[tk.Entry],
    obstacle_positions: list[np.ndarray],
    auto_graph_scale: tk.StringVar,
    cntrl_method: tk.StringVar,
    vector_field_type: tk.StringVar,
) -> None:
    """Using the input from the GUI, set up parameters and run the simulation.

    Args:
        cntrl_param_entries: list of entry widgets for controller parameters
        sim_param_entries: list of entry widgets for sim parameters
        plot_param_entries: list of entry widgets for plotting parameters
        obstacle_param_entries: list of entry widgets for obstacle parameters
        obstacle_positions: list of obstacle positions (list of [x, y]^T)
        auto_graph_scale: string variable tied to the auto scale checkbox
        cntrl_method: string variable tied to the control type radio buttons
        vector_field_type: string variable tied to vector field type for obstacle avoidance

    Returns:
        Nothing
    """
    # Extract float values from the entry widgets
    cntrl_param_values = get_entry_values(cntrl_param_entries)
    sim_param_values = get_entry_values(sim_param_entries)
    obstacle_param_values = get_entry_values(obstacle_param_entries)
    plot_param_values = get_entry_values(plot_param_entries)

    # Define controller parameters
    #   Parse the controller type string variable
    if cntrl_method.get() == "io":
        control_method = CntrlType.INPUT_OUTPUT
    elif cntrl_method.get() == "veloc":
        control_method = CntrlType.VELOCITY
    else:
        control_method = CntrlType.NONLINEAR
    cntrl_params = CntrlParams(
        max_velocity=cntrl_param_values[0],
        cntrl_type=control_method,
        v_prop_gain=cntrl_param_values[1],
        w_prop_gain=cntrl_param_values[2],
        point_distance=cntrl_param_values[3],
    )

    # Define obstacle params
    #   Parse the vector field type string variable
    if vector_field_type.get() == "cw_swirl":
        vector_field_type = VectorFieldType.SWIRL_CW
    elif vector_field_type.get() == "ccw_swirl":
        vector_field_type = VectorFieldType.SWIRL_CCW
    else:
        vector_field_type = VectorFieldType.RADIAL
    obstacle_params = ObstacleParams(
        vector_field_type=vector_field_type,
        inner_radius=obstacle_param_values[0],
        outer_radius=obstacle_param_values[1],
        weight=obstacle_param_values[2],
    )

    # Define simulation parameters
    sim_params = SimParams(
        goal_position=np.array([[sim_param_values[0]], [sim_param_values[1]]]),
        initial_state=np.array(
            [[sim_param_values[2]], [sim_param_values[3]], [sim_param_values[4]]]
        ),
        cntrl_params=cntrl_params,
        obstacle_params=obstacle_params,
        obstacle_positions=obstacle_positions,
        timestep=sim_param_values[5],
        duration=sim_param_values[6],
    )

    # Define plotting parameters for animation
    x_scale = (plot_param_values[2], plot_param_values[1])
    y_scale = (plot_param_values[4], plot_param_values[3])
    #   Parse the auto scale string variable
    if auto_graph_scale.get() == "f":
        auto_scale = False
    else:
        auto_scale = True
    plot_params = PlotParams(
        auto_scale=auto_scale,
        padding=plot_param_values[0],
        x_scale=x_scale,
        y_scale=y_scale,
        refresh_rate=plot_param_values[5],
    )

    # Run simulation and animate results
    simulate_and_animate(sim_params=sim_params, plot_params=plot_params)


def create_cntrl_param_frame(
    entry_width: int, master: tk.Tk
) -> tuple[tk.Frame, tk.StringVar, list[tk.Entry]]:
    """Create the control parameter frame and elements within.

    Args:
        entry_width: width of entry widgets
        master: master frame or window

    Returns:
        (tkinter.Frame, tkinter.StringVar, list[tkinter.Entry]):
        (control param frame, control type string variable, list of entry widgets)
    """
    cntrl_param_frame = tk.Frame(master=master)

    #   Create entry widgets for controller parameters
    cntrl_param_title = "Controller Parameters:"
    cntrl_params = {
        "Max Velocity (m/s):": 3.0,
        "Velocity Prop. Gain:": 1.0,
        "Angular Velocity Prop. Gain:": 5.0,
        "Point Distance (m):": 0.2,
    }
    (cntrl_param_entry_frame, cntrl_param_entries) = create_entry_column_with_title(
        master=cntrl_param_frame,
        entry_width=entry_width,
        entry_labels=list(cntrl_params.keys()),
        entry_defaults=list(cntrl_params.values()),
        title=cntrl_param_title,
    )

    #   Create a frame in which to house the control method selector radio buttons
    cntrl_method_frame = tk.Frame(master=cntrl_param_frame)
    #       Create a label for the radio buttons
    cntrl_method_label = tk.Label(master=cntrl_method_frame, text="Controller type:")
    #       Create the radio buttons
    cntrl_method = tk.StringVar()
    io_cntrl = tk.Radiobutton(
        master=cntrl_method_frame,
        text="Input/Output",
        variable=cntrl_method,
        value="io",
    )
    io_cntrl_zero = tk.Radiobutton(
        master=cntrl_method_frame,
        text="Velocity",
        variable=cntrl_method,
        value="veloc",
    )
    df_cntrl = tk.Radiobutton(
        master=cntrl_method_frame,
        text="Nonlinear",
        variable=cntrl_method,
        value="nonlinear",
    )
    #       Organize the radio buttons and label within the frame
    cntrl_method_label.grid(row=0, column=0, sticky="w")
    io_cntrl.grid(row=0, column=1, sticky="w")
    io_cntrl_zero.grid(row=1, column=1, sticky="w")
    df_cntrl.grid(row=2, column=1, sticky="w")

    #   Organize the entry widgets and the radio buttons within the control parameter frame
    cntrl_param_entry_frame.grid(row=0, column=0, sticky="w")
    cntrl_method_frame.grid(row=1, column=0, sticky="w")

    return (cntrl_param_frame, cntrl_method, cntrl_param_entries)


def create_sim_param_frame(
    entry_width: int, master: tk.Tk
) -> tuple[tk.Frame, list[tk.Entry]]:
    """Create the sim parameter frame and elements within.

    Args:
        entry_width: width of entry widgets
        master: master frame or window

    Returns:
        (tkinter.Frame, tkinter.StringVar, list[tkinter.Entry]):
        (sim param frame, list of entry widgets)
    """
    sim_param_title = "Simulation Parameters:"
    sim_params = {
        "Goal X (m):": 5.0,
        "Goal Y (m):": 5.0,
        "Initial X (m):": -5.0,
        "Initial Y (m):": -5.0,
        "Initial Theta (rad):": np.pi / 4,
        "Timestep (s):": 0.01,
        "Duration (s):": 30.0,
    }
    (sim_param_frame, sim_param_entries) = create_entry_column_with_title(
        master=master,
        entry_width=entry_width,
        entry_labels=list(sim_params.keys()),
        entry_defaults=list(sim_params.values()),
        title=sim_param_title,
    )

    return (sim_param_frame, sim_param_entries)


def create_obstacle_param_frame(
    master: tk.Tk, entry_width: int
) -> tuple[tk.Frame, tk.StringVar, list[tk.Entry]]:
    """Create the obstacle parameter frame and elements within.

    Args:
        entry_width: width of entry widgets
        master: master frame or window

    Returns:
        (tkinter.Frame, tkinter.StringVar, list[tkinter.Entry]):
        (obstacle param frame, vector field string variable, list of entry widgets)
    """
    # Outer Frame
    obstacle_param_frame = tk.Frame(master=master)

    # Parameter entry widgets
    obstacle_param_title = "Obstacle Parameters:"
    obstacle_params = {
        "Inner Radius (m):": 1.0,
        "Outer Radius (m)": 3.0,
        "Weight:": 1.0,
    }
    (obstacle_param_entry_frame, obstacle_param_entries) = (
        create_entry_column_with_title(
            master=obstacle_param_frame,
            entry_width=entry_width,
            entry_labels=list(obstacle_params.keys()),
            entry_defaults=list(obstacle_params.values()),
            title=obstacle_param_title,
        )
    )

    # Frame for radio buttons and label
    vector_field_type_frame = tk.Frame(master=obstacle_param_frame)

    # Label for vector field type
    vector_field_label = tk.Label(
        master=vector_field_type_frame, text="Vector Field Type:"
    )

    # Radio buttons for vector field type
    vector_field_type = tk.StringVar()
    vector_field_radial = tk.Radiobutton(
        master=vector_field_type_frame,
        text="Radial",
        variable=vector_field_type,
        value="radial",
    )
    vector_field_swirl_cw = tk.Radiobutton(
        master=vector_field_type_frame,
        text="CW Swirl",
        variable=vector_field_type,
        value="cw_swirl",
    )
    vector_field_swirl_ccw = tk.Radiobutton(
        master=vector_field_type_frame,
        text="CCW Swirl",
        variable=vector_field_type,
        value="ccw_swirl",
    )

    # Organize vector field elements
    vector_field_label.grid(row=0, column=0, sticky="w")
    vector_field_radial.grid(row=0, column=1, sticky="w")
    vector_field_swirl_cw.grid(row=1, column=1, sticky="w")
    vector_field_swirl_ccw.grid(row=2, column=1, sticky="w")

    # Organize the rest of the elements
    obstacle_param_entry_frame.grid(row=0, column=0, sticky="w")
    vector_field_type_frame.grid(row=1, column=0, sticky="w")

    return (obstacle_param_frame, vector_field_type, obstacle_param_entries)


def create_plot_param_frame(
    master: tk.Tk, entry_width: int
) -> tuple[tk.Frame, tk.StringVar, list[tk.Entry]]:
    """Create the plot parameter frame and elements within.

    Args:
        entry_width: width of entry widgets
        master: master frame or window

    Returns:
        (tkinter.Frame, tkinter.StringVar, list[tkinter.Entry]):
        (plot param frame, auto scale string variable, list of entry widgets)
    """
    plot_param_frame = tk.Frame(master=master)

    #   Create entry widgets for plotting parameters
    plot_param_title = "Plotting Parameters:"
    plot_params = {
        "Padding (percent):": 10.0,
        "X Max (m):": 10.0,
        "X Min (m):": -10.00,
        "Y Max (m):": 10.0,
        "Y Min (m):": -10.0,
        "Refresh Rate (Hz):": 10.0,
    }
    (plot_param_entry_frame, plot_param_entries) = create_entry_column_with_title(
        master=plot_param_frame,
        entry_width=entry_width,
        entry_labels=list(plot_params.keys()),
        entry_defaults=list(plot_params.values()),
        title=plot_param_title,
    )

    #   Create a checkbox for the auto graph scale option
    auto_graph_scale = tk.StringVar()
    auto_scale_check = tk.Checkbutton(
        master=plot_param_frame,
        text="Auto Set Graph Scale",
        variable=auto_graph_scale,
        onvalue="t",
        offvalue="f",
    )

    #   Organize the elements
    plot_param_entry_frame.grid(row=0, column=0, sticky="w")
    auto_scale_check.grid(row=1, column=0, sticky="w")

    return (plot_param_frame, auto_graph_scale, plot_param_entries)


def create_add_obstacle_frame(
    entry_width: int, master: tk.Tk
) -> tuple[tk.Frame, list[np.ndarray]]:
    """Create the add obstacle frame and elements within.

    Args:
        entry_width: width of entry widgets
        master: master frame or window

    Returns:
        (tkinter.Frame, list[tkinter.Entry]):
        (obstacle param frame, list of obstacle positions (list of [x, y]^T))
    """
    add_obstacle_frame = tk.Frame(master=master)

    #   Create entry widgets for obstacle coordinates
    add_obstacle_title = "Add Obstacles:"
    obstacle_position = {"Obstacle X (m):": 0.0, "Obstacle Y (m):": 0.0}
    (add_obstacle_entry_frame, add_obstacle_entries) = create_entry_column_with_title(
        master=add_obstacle_frame,
        entry_width=entry_width,
        entry_labels=list(obstacle_position.keys()),
        entry_defaults=list(obstacle_position.values()),
        title=add_obstacle_title,
    )

    #   Create a button for adding obstacles
    add_obstacle_button = tk.Button(master=add_obstacle_frame, text="Add Obstacle")

    #   Create a text widget for displaying obstacle coordinates
    add_obstacle_text = tk.Text(master=add_obstacle_frame, height=5)
    add_obstacle_text.insert(index="1.0", chars="Obstacles:")
    add_obstacle_text["state"] = (
        "disabled"  # Disable so user cannot edit the text widget
    )

    #   Create a button for clearing all obstacles
    remove_obstacle_button = tk.Button(
        master=add_obstacle_frame, text="Clear Obstacles"
    )

    #   Organize the elements within the frame
    add_obstacle_entry_frame.grid(row=0, column=0, sticky="w")
    add_obstacle_button.grid(row=1, column=0, sticky="w", padx=10, pady=10)
    remove_obstacle_button.grid(row=2, column=0, sticky="w", padx=10, pady=10)
    add_obstacle_text.grid(row=3, column=0, sticky="w")

    #   Variable for obstacle position list, initialized with default obstacles
    obstacle_positions: list[np.ndarray] = [
        np.array([[-3.0], [-2.5]]),
        np.array([[0.0], [-2.0]]),
        np.array([[4.0], [0.0]]),
    ]

    #   Populate the text widget with the default obstacles
    add_obstacle_text["state"] = "normal"
    for position in obstacle_positions:
        text = "\n(" + str(position.item(0)) + ", " + str(position.item(1)) + ")"
        add_obstacle_text.insert("end", text)
    add_obstacle_text["state"] = "disabled"

    #   "Add obstacle" functionality
    add_obstacle_button.bind(
        sequence="<1>",
        func=lambda e: obstacle_positions.append(
            add_obstacle(add_obstacle_entries, add_obstacle_text)
        ),
    )

    #   "Clear obstacles" functionality
    remove_obstacle_button.bind(
        sequence="<1>",
        func=(lambda e: clear_obstacles(obstacle_positions, add_obstacle_text)),
    )

    return (add_obstacle_frame, obstacle_positions)


def run_gui() -> None:  # pylint:disable=too-many-locals
    """Runs a GUI for the Go-to-goal Simulator."""

    # Set up the window
    window = tk.Tk()
    window.title("GTG Sim")

    # Constants
    entry_width: int = 10

    # Frame for Controller Parameters ------------------------------------------------------------
    (cntrl_param_frame, cntrl_method, cntrl_param_entries) = create_cntrl_param_frame(
        entry_width=entry_width, master=window
    )

    # Frame for Sim Parameters ------------------------------------------------------------
    (sim_param_frame, sim_param_entries) = create_sim_param_frame(
        entry_width=entry_width, master=window
    )

    # Frame for Obstacle Parameters --------------------------------------------------------------
    (obstacle_param_frame, vector_field_type, obstacle_param_entries) = (
        create_obstacle_param_frame(master=window, entry_width=entry_width)
    )

    # Frame for adding obstacles -----------------------------------------------------------------
    (add_obstacle_frame, obstacle_positions) = create_add_obstacle_frame(
        entry_width=entry_width, master=window
    )

    # Frame for Plotting Parameters ------------------------------------------------------------
    (plot_param_frame, auto_graph_scale, plot_param_entries) = create_plot_param_frame(
        master=window, entry_width=entry_width
    )

    # Organize the top-level frames
    cntrl_param_frame.grid(row=0, column=0, sticky="w", padx=10, pady=10)
    sim_param_frame.grid(row=1, column=0, sticky="w", padx=10, pady=10)
    obstacle_param_frame.grid(row=2, column=0, sticky="w", padx=10, pady=10)
    add_obstacle_frame.grid(row=3, column=0, sticky="w", padx=10, pady=10)
    plot_param_frame.grid(row=4, column=0, sticky="w", padx=10, pady=10)

    # Add a button for running the sim
    btn_run_sim = tk.Button(master=window, text="Run sim!")
    btn_run_sim.grid(row=5, column=0, sticky="e", padx=10, pady=10)

    # Run the sim when the "Run sim!" button is pressed
    btn_run_sim.bind(
        sequence="<1>",
        func=lambda e: run_sim_from_gui(
            cntrl_param_entries=cntrl_param_entries,
            sim_param_entries=sim_param_entries,
            obstacle_param_entries=obstacle_param_entries,
            obstacle_positions=obstacle_positions,
            plot_param_entries=plot_param_entries,
            auto_graph_scale=auto_graph_scale,
            cntrl_method=cntrl_method,
            vector_field_type=vector_field_type,
        ),
    )

    # Run the application
    window.mainloop()


if __name__ == "__main__":
    run_gui()
