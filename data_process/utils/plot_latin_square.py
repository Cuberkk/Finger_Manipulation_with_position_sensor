"""Plot user trial strips with python -m data_process.utils.plot_latin_square."""

import json
from itertools import groupby
from operator import attrgetter
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch, Rectangle

from utils.gui.study_model import load_trials, trials_for_user


STUDY_DIR = Path(__file__).resolve().parents[2] / "docs" / "user_study_docs"
TASK_COLORS = {"Roll": "#cf4747", "Pitch": "#318651", "Yaw": "#3b72bd", "Gait": "#92979e"}


def plot_trial_layout():
    """Plot each user's first object block and label their object order."""
    assignments = json.loads((STUDY_DIR / "user_set_assignments.json").read_text(encoding="utf-8"))
    sets_path = STUDY_DIR / "latin_square_design" / "task_sets.json"
    task_sets = json.loads(sets_path.read_text(encoding="utf-8"))
    trials = load_trials(STUDY_DIR / "Trials_lookup.csv")
    task_codes = {task: index for index, task in enumerate(TASK_COLORS)}
    colormap = ListedColormap(list(TASK_COLORS.values()))
    practice_hatch = "///"

    height = 0.74 * len(assignments) + 1.10
    fig, axes = plt.subplots(len(assignments), 1, figsize=(10.8, height), sharex=True, squeeze=False)
    fig.subplots_adjust(left=0.085, right=0.99, bottom=0.44 / height,
                        top=1 - 0.66 / height, hspace=0.85)
    legend = [Patch(facecolor=color, label=task) for task, color in TASK_COLORS.items()]
    legend.append(Patch(facecolor="white", edgecolor="#626973", hatch=practice_hatch,
                        label="Practice set"))
    fig.legend(handles=legend, loc="upper center", bbox_to_anchor=(0.54, 1),
               ncol=len(legend), frameon=False)
    trial_count = 0
    for user, ax in zip(assignments, axes[:, 0]):
        sequence = trials_for_user(trials, user, assignments, task_sets)
        blocks = groupby(sequence, key=attrgetter("diameter_mm"))
        first_diameter, first_block = next(blocks)
        row = list(first_block)
        trial_count = max(trial_count, len(row))
        second_diameter, _ = next(blocks)

        values = [[task_codes[trial.task_name] for trial in row]]
        ax.pcolormesh(values, cmap=colormap, vmin=0, vmax=len(TASK_COLORS) - 1,
                      edgecolors="white", linewidth=0.45)
        for column, trial in enumerate(row):
            if trial.practice:
                ax.add_patch(Rectangle((column, 0), 1, 1, fill=False, hatch=practice_hatch,
                                       edgecolor="white", linewidth=0, zorder=2))
        ax.set_axis_off()
        ax.set_title(f"{first_diameter}-->{second_diameter}", fontsize=12, pad=5)
        ax.annotate(user, (0, 0.5), xycoords="axes fraction", xytext=(-7, 0),
                    textcoords="offset points", ha="right", va="center", fontsize=9)

    bottom_axis = axes[-1, 0]
    bottom_axis.set_axis_on()
    bottom_axis.yaxis.set_visible(False)
    for spine in bottom_axis.spines.values():
        spine.set_visible(False)
    bottom_axis.set_xlim(0, trial_count)
    bottom_axis.set_xticks([column + 0.5 for column in range(trial_count)],
                           labels=range(1, trial_count + 1), fontsize=8)
    bottom_axis.tick_params(axis="x", length=0)
    bottom_axis.set_xlabel("Trial position")
    return fig


if __name__ == "__main__":
    output = Path("latin_square_heatmap.png")
    figure = plot_trial_layout()
    figure.savefig(output, dpi=200, bbox_inches="tight")
    plt.close(figure)
    print(f"Saved trial layout to {output.resolve()}")
