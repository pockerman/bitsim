"""Draw the traces of hello_world_for_real as Gantt charts, a panel for each run on one time axis.

Run hello_world_for_real first: it writes the traces. Needs bitsim's Python package and matplotlib.
Usage: python plot_traces.py [directory of the traces, by default this one]
"""

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from bitsim.stack_trace import plot_gantt, read_trace

RUNS = [("simulated.csv", "1. Simulated, guessed time"),
        ("on_threads.csv", "2. For real, on threads"),
        ("as_processes.csv", "3. For real, as processes"),
        ("simulated_measured.csv", "4. Simulated, times measured in 2")]
TASKS = ["talker", "listener"]
END = 0.1  # [s]: five messages


def main():
    directory = Path(sys.argv[1] if len(sys.argv) > 1 else ".")
    figure, panels = plt.subplots(len(RUNS), 1, figsize=(10, 7.5), sharex=True)
    for panel, (trace, title) in zip(panels, RUNS):
        plot_gantt(read_trace(directory / trace), TASKS, 0.0, END, ax=panel)
        panel.set_title(title, loc="left", fontsize=10)
    # One time axis and one legend, at the bottom, for all the panels
    for panel in panels[:-1]:
        panel.set_xlabel("")
        panel.get_legend().remove()
    panels[-1].get_legend().set_bbox_to_anchor((0.5, -0.45))
    figure.tight_layout()
    figure.savefig(directory / "hello_world_for_real.png", dpi=110)


if __name__ == "__main__":
    main()
