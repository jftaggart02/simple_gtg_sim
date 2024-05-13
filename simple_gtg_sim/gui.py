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
)


TITLE_FONT = ("Helvetica", 12, "bold")


def create_entry_column(
    master: tk.Tk,
    label_list: list[str],
    entry_width: float,
    default_values: list[float],
) -> tuple[tk.Frame, list[tk.Entry]]:
    """Create a column of entries with labels.

    Args:
        master: the master frame/window
        label_list: a list of strings for the label text
        entry_width: width (characters) of entries
        default_values: default values for entries

    Returns:
        tuple[tk.Frame, list[tk.Label]]: (created frame, list of entry objects)
    """
    # Create the frame in which the labels will live
    frame = tk.Frame(master=master)

    entry_list = []

    # Create the labels and place them in the same column
    index = 0
    for label_text in label_list:
        # Create the label
        tk_label = tk.Label(master=frame, text=label_text)
        tk_label.grid(row=index, column=0, sticky="w")

        # Create the entry
        entry = tk.Entry(master=frame, width=entry_width)
        entry.insert(0, default_values[index])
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
    """Create a column of entries. A title is at the top, and there are labels to the left of each
    entry.

    Args:
        master: master frame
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
    """Get the values of the entry objects in the list.

    Args:
        entry_list: a list of entry objects

    Returns:
        list[float]: the float values of the entry objects in a list
    """
    value_list: list[float] = []
    for entry in entry_list:
        value_list.append(float(entry.get()))

    return value_list


def add_obstacle(entry_list: list[tk.Entry], display_text: tk.Text) -> np.ndarray:
    """Todo"""
    entry_values = get_entry_values(entry_list=entry_list)
    obstacle_x = entry_values[0]
    obstacle_y = entry_values[1]

    obstacle_text = "\n(" + str(obstacle_x) + ", " + str(obstacle_y) + ")"

    display_text["state"] = "normal"
    display_text.insert(index="end", chars=obstacle_text)
    display_text["state"] = "disabled"

    return np.array([[obstacle_x], [obstacle_y]])


def clear_obstacles(obstacle_positions: list[np.ndarray], display_text: tk.Text):
    """Todo"""
    obstacle_positions.clear()

    display_text["state"] = "normal"
    display_text.delete("1.0", "end")
    display_text.insert("1.0", "Obstacles:")
    display_text["state"] = "disabled"


def run_sim_from_gui(
    cntrl_param_entries: list[tk.Entry],
    sim_param_entries: list[tk.Entry],
    plot_param_entries: list[tk.Entry],
    obstacle_param_entries: list[tk.Entry],
    obstacle_positions: list[np.ndarray],
    auto_graph_scale: tk.StringVar,
    cntrl_method: tk.StringVar,
):
    """Todo"""
    cntrl_param_values = get_entry_values(cntrl_param_entries)
    sim_param_values = get_entry_values(sim_param_entries)
    obstacle_param_values = get_entry_values(obstacle_param_entries)
    plot_param_values = get_entry_values(plot_param_entries)

    # Define controller parameters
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

    # Obstacle params
    obstacle_params = ObstacleParams(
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


def run_gui():
    """Runs a GUI for the GTG Simulator."""

    # Set up the window
    window = tk.Tk()
    window.title("GTG Sim")

    # Constants
    entry_width = 10

    # Frame for Controller Parameters ------------------------------------------------------------
    #   Outer frame
    cntrl_param_frame = tk.Frame(master=window)
    #   The cntrl param entry boxes sit within the outer frame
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
    cntrl_param_entry_frame.grid(row=0, column=0, sticky="w")
    #   The cntrl method frame sits within the outer frame
    cntrl_method_frame = tk.Frame(master=cntrl_param_frame)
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
    cntrl_method_label = tk.Label(master=cntrl_method_frame, text="Controller type:")
    cntrl_method_label.grid(row=0, column=0, sticky="w")
    io_cntrl.grid(row=0, column=1, sticky="w")
    io_cntrl_zero.grid(row=1, column=1, sticky="w")
    df_cntrl.grid(row=2, column=1, sticky="w")
    cntrl_method_frame.grid(row=1, column=0, sticky="w")

    # Frame for Sim Parameters ------------------------------------------------------------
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
        master=window,
        entry_width=entry_width,
        entry_labels=list(sim_params.keys()),
        entry_defaults=list(sim_params.values()),
        title=sim_param_title,
    )

    # Frame for Obstacle Parameters --------------------------------------------------------------
    obstacle_param_title = "Obstacle Parameters:"
    obstacle_params = {
        "Inner Radius (m):": 1.0,
        "Outer Radius (m)": 3.0,
        "Weight:": 1.0,
    }
    (obstacle_param_frame, obstacle_param_entries) = create_entry_column_with_title(
        master=window,
        entry_width=entry_width,
        entry_labels=list(obstacle_params.keys()),
        entry_defaults=list(obstacle_params.values()),
        title=obstacle_param_title,
    )

    # Frame for adding obstacles -----------------------------------------------------------------
    add_obstacle_frame = tk.Frame(master=window)
    add_obstacle_title = "Add Obstacles:"
    obstacle_position = {"Obstacle X (m):": 0.0, "Obstacle Y (m):": 0.0}
    (add_obstacle_entry_frame, add_obstacle_entries) = create_entry_column_with_title(
        master=add_obstacle_frame,
        entry_width=entry_width,
        entry_labels=list(obstacle_position.keys()),
        entry_defaults=list(obstacle_position.values()),
        title=add_obstacle_title,
    )
    add_obstacle_entry_frame.grid(row=0, column=0, sticky="w")
    add_obstacle_button = tk.Button(master=add_obstacle_frame, text="Add Obstacle")
    add_obstacle_button.grid(row=1, column=0, sticky="w", padx=10, pady=10)
    add_obstacle_text = tk.Text(master=add_obstacle_frame, height=5)
    add_obstacle_text.insert(index="1.0", chars="Obstacles:")
    add_obstacle_text.grid(row=3, column=0, sticky="w")
    add_obstacle_text["state"] = "disabled"
    remove_obstacle_button = tk.Button(
        master=add_obstacle_frame, text="Clear Obstacles"
    )
    remove_obstacle_button.grid(row=2, column=0, sticky="w", padx=10, pady=10)

    #   Variable for obstacle position list
    obstacle_positions: list[np.ndarray] = [
        np.array([[-3.0], [-2.5]]),
        np.array([[0.0], [-2.0]]),
        np.array([[4.0], [0.0]]),
    ]
    add_obstacle_text["state"] = "normal"
    for position in obstacle_positions:
        text = "\n(" + str(position.item(0)) + ", " + str(position.item(1)) + ")"
        add_obstacle_text.insert("end", text)
    add_obstacle_text["state"] = "disabled"
    #   Add obstacle functionality
    add_obstacle_button.bind(
        sequence="<1>",
        func=lambda e: obstacle_positions.append(
            add_obstacle(add_obstacle_entries, add_obstacle_text)
        ),
    )
    #   Remove obstacle functionality
    remove_obstacle_button.bind(
        sequence="<1>",
        func=(lambda e: clear_obstacles(obstacle_positions, add_obstacle_text)),
    )

    # Frame for Plotting Parameters ------------------------------------------------------------
    plot_param_frame = tk.Frame(master=window)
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
    plot_param_entry_frame.grid(row=0, column=0, sticky="w")
    auto_graph_scale = tk.StringVar()
    auto_scale_check = tk.Checkbutton(
        master=plot_param_frame,
        text="Auto Set Graph Scale",
        variable=auto_graph_scale,
        onvalue="t",
        offvalue="f",
    )
    auto_scale_check.grid(row=1, column=0, sticky="w")

    # Organize the top-level frames
    cntrl_param_frame.grid(row=0, column=0, sticky="w", padx=10, pady=10)
    sim_param_frame.grid(row=1, column=0, sticky="w", padx=10, pady=10)
    obstacle_param_frame.grid(row=2, column=0, sticky="w", padx=10, pady=10)
    add_obstacle_frame.grid(row=3, column=0, sticky="w", padx=10, pady=10)
    plot_param_frame.grid(row=4, column=0, sticky="w", padx=10, pady=10)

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
        ),
    )

    # Run the application
    window.mainloop()


if __name__ == "__main__":
    run_gui()
