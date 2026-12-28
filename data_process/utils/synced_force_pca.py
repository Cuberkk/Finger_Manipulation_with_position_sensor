"""Load synchronized force trials and plot descriptive finger-frame PCA results."""

import csv
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LinearSegmentedColormap
from matplotlib.ticker import MaxNLocator, PercentFormatter

from data_process.utils.cycle_holding import read_accumulated_angle, trim_cycle_holds
from data_process.utils.finger_frame_trial import FONT, _shade_cycles
from data_process.utils.study_data import analysis_directory, cycle_source_interval
from data_process.utils.sync_finger_forces import SYNC_DIR, SYNC_HEADER
from utils.gui.study_io import participant_directories
from utils.paths import STUDY_DATA_DIR


def successful_cycle_mask(stamps, cycles):
    """Assign a shared endpoint to the ending attempt, including failed attempts."""
    keep = np.zeros(len(stamps), dtype=bool)
    previous_end = None
    for cycle in cycles:
        start, end = cycle_source_interval(cycle)
        if previous_end is not None and start < previous_end:
            raise ValueError(f"Overlapping cycle interval ({start}, {end})")
        if not cycle["failed"]:
            first = np.searchsorted(stamps, start, side="right" if start == previous_end else "left")
            keep[first:np.searchsorted(stamps, end, side="right")] = True
        previous_end = end
    return keep


def _participant_file(root, user, relative):
    """Resolve each file separately because a new summary can include older trials."""
    participant = analysis_directory(root, user)
    for folder in participant_directories(participant):
        path = folder / relative
        if path.is_file():
            return path
    return participant / relative


def load_force_trials(user, diameter_mm, successful_cycles_only=True, *,
                      remove_holding=True, include_practice=False):
    """Load numbered trials and optionally the separate Practice recording for each task."""
    summary = _participant_file(SYNC_DIR, user, "sync_summary.csv")
    folder = summary.parent
    groups = {}
    with summary.open(encoding="utf-8", newline="") as stream:
        for row in csv.DictReader(stream):
            practice = row["trial"] == "Practice"
            if int(row["diameter_mm"]) != diameter_mm or (practice and not include_practice):
                continue
            if row["status"] != "saved":
                print(f"Excluded {row['task']} trial {row['trial']} ({row['status']}): {row['detail']}")
                continue
            task = row["task"]
            number = "Practice" if practice else int(row["trial"])
            relative = Path(row["file"])
            if relative.is_absolute() or ".." in relative.parts or relative.parts[:2] != (f"{diameter_mm}mm", task):
                raise ValueError(f"Unexpected synchronized path: {relative}")
            path = folder / relative
            with path.open(encoding="utf-8", newline="") as source:
                if tuple(next(csv.reader(source), [])) != SYNC_HEADER:
                    raise ValueError(f"Expected two time columns and nine finger-force columns in {path}")
                data = np.loadtxt(source, delimiter=",", ndmin=2)
            if data.shape != (int(row["synced_rows"]), len(SYNC_HEADER)):
                raise ValueError(f"Row or column count differs from the synchronization summary for {path}")
            stamps, time = data[:, 0], data[:, 1]
            baseline = float(row["baseline_source_timestamp_sec"])
            if (not np.all(np.diff(stamps) > 0) or not np.isfinite(stamps).all()
                    or not np.allclose(stamps - baseline, time, rtol=0, atol=1e-6)):
                raise ValueError(f"Invalid synchronized time axis in {path}")

            # Older summaries stored the timestamped attempt directly in the CSV path.
            source_folder = relative.parent
            source_trial = row.get("source_trial")
            if source_trial:
                prefix = "Practice_" if practice else f"Trial{number}_"
                if Path(source_trial).name != source_trial or not source_trial.startswith(prefix):
                    raise ValueError(f"Unexpected source trial folder: {source_trial}")
                source_folder = source_folder.with_name(source_trial)
            metadata = _participant_file(STUDY_DATA_DIR, user, source_folder / "trial_metadata.json")
            meta = {}
            if metadata.is_file():
                meta = json.loads(metadata.read_text(encoding="utf-8"))
                if meta["baseline_source_timestamp_sec"] != baseline:
                    raise ValueError(f"Trial baseline mismatch for {path}")
            cycles = meta.get("cycle_results", [])
            angle_path = metadata.with_name("rotation_axis_error.csv")
            # New exports record the original boundaries. Older tables can be
            # trimmed in memory with the same detector, without rewriting them.
            saved_intervals = row.get("holding_intervals_source_sec")
            holding_rows = int(row.get("holding_rows") or 0)
            intervals = []
            if remove_holding:
                if saved_intervals:
                    intervals = json.loads(saved_intervals)
                else:
                    data, intervals = trim_cycle_holds(data, angle_path, meta)
                    holding_rows = len(stamps) - len(data)
            elif holding_rows:
                raise ValueError("To include holds, rerun synchronization with REMOVE_HOLDING = False.")
            stamps, time, force = data[:, 0], data[:, 1], data[:, 2:]
            keep = np.isfinite(force).all(axis=1)
            if successful_cycles_only:
                if not cycles:
                    raise ValueError(f"No automatic cycles in {metadata}. Use full-trial mode to include this trial.")
                keep &= successful_cycle_mask(stamps, cycles)
            if keep.sum() < 2:
                raise ValueError(f"Too few usable force samples in {path}")
            if number in groups.setdefault(task, {}):
                raise ValueError(f"Duplicate synchronized trial for {task} {number}")
            groups[task][number] = dict(
                time=time, force=force, keep=keep, cycles=cycles, baseline=baseline, angle_path=angle_path,
                holding_rows=holding_rows, holding_intervals=np.asarray(intervals).reshape(-1, 2) - baseline,
            )
    if not groups:
        scope = "trials" if include_practice else "formal trials"
        raise ValueError(f"No synchronized {scope} for {folder.name} at {diameter_mm} mm")
    return {name: groups[name] for name in ("Roll", "Pitch", "Yaw", "Gait") if name in groups}


STYLE = {"font.family": FONT, "font.size": 11, "axes.spines.top": False, "axes.spines.right": False,
         "figure.facecolor": "white", "axes.facecolor": "white", "axes.edgecolor": "#999999"}


@plt.rc_context(STYLE)
def plot_variance(models, trials, caption, task_colors=None):
    """Compare individual and cumulative variance using a shared task legend."""
    colors = {"Roll": "#C64941", "Pitch": "#16815F", "Yaw": "#286DB8", "Gait": "#8453A6"}
    if task_colors:
        colors.update(task_colors)
    count = len(models)
    height = 5.85 + .36 * count
    fig = plt.figure(figsize=(12.8, height))
    fig.text(.025, 1 - .34 / height, "Explained force variance by task", fontsize=18, weight="bold")
    fig.text(.025, 1 - .63 / height, caption, fontsize=11, color="#444444")
    grid = fig.add_gridspec(1, 2, left=.065, right=.955, top=1 - 1.26 / height,
                            bottom=1 - 4.17 / height, wspace=.21)
    bars, curves = [fig.add_subplot(cell) for cell in grid]
    components = np.arange(1, 10)
    width = .8 / count
    rows = []
    for i, (task, model) in enumerate(models.items()):
        percent = model["percent"]
        cumulative = np.cumsum(percent)
        offset = (i - (count - 1) / 2) * width
        bars.bar(components + offset, percent, width=.9 * width, color=colors[task])
        curves.plot(components, cumulative, label=task, color=colors[task], marker="os^D"[i],
                    ls=["-", "--", "-.", ":"][i], lw=2.1, ms=6.3, markerfacecolor="white",
                    markeredgewidth=1.55)
        group = trials[task]
        rows.append([task, len(group), f"{sum(t['keep'].sum() for t in group.values()):,}",
                     *(f"{c:.1f}%" for c in cumulative[:3]),
                     *(np.searchsorted(cumulative, level) + 1 for level in (90, 95))])

    for ax, title, label in ((bars, "Variance per component", "Principal component"),
                             (curves, "Cumulative variance", "Number of components")):
        ax.set_title(title, loc="left", fontsize=13, weight="bold", pad=11)
        ax.set_xticks(components)
        ax.set_xlabel(label, labelpad=8)
        ax.yaxis.set_major_formatter(PercentFormatter(100, decimals=0))
        ax.spines["left"].set_visible(False)
        ax.tick_params(length=0, pad=6, labelsize=10)
        ax.set_axisbelow(True)
        ax.grid(axis="y", color="#dedede", lw=.7)
    bars.set_xlim(.45, 9.55)
    bars.set_ylim(0, min(100, 10 * np.ceil(max(m["percent"][0] for m in models.values()) / 10 + .25)))
    curves.set(xlim=(.85, 9.15), ylim=(0, 104), yticks=range(0, 101, 20))
    for level, ls in ((90, "--"), (95, ":")):
        curves.axhline(level, lw=.95, ls=ls, color="#666666", zorder=1)
        curves.annotate(f"{level}%", (1, level), xycoords=curves.get_yaxis_transform(),
                        xytext=(5, 0), textcoords="offset points", va="center", fontsize=9, color="#444444")
    curves.legend(loc="upper right", bbox_to_anchor=(.985, 1 - .12 / height),
                  bbox_transform=fig.transFigure, ncol=count, frameon=False, handlelength=2.6,
                  columnspacing=1.5, fontsize=11)

    # Keep the table monochrome, independent of the task palette.
    table = fig.add_axes([.025, .46 / height, .95, (.36 * (count + 1)) / height])
    table.set(xlim=(0, 1), ylim=(0, count + 1))
    table.set_axis_off()
    table.axhspan(count, count + 1, color="#eeeeee", lw=0)
    columns = [.018, .205, .335, .466, .593, .72, .85, .955]
    header = ["Task", "Trials", "Samples", "PC1", "PC1–2", "PC1–3", "K90", "K95"]
    for i, row in enumerate([header, *rows]):
        y = count - i
        for x, value in zip(columns, row):
            table.text(x, y + .5, value, ha="left" if x == columns[0] else "center",
                       va="center", fontsize=11, weight="bold" if not i or x == columns[0] else "normal")
        table.axhline(y, color="#aaaaaa" if not i else "#d4d4d4", lw=.7)
    fig.text(.025, .16 / height, "K90 and K95 give the fewest components needed to explain 90% and 95% of variance.",
             color="#444444", fontsize=10)
    return fig


def _heatmap(ax, values, cmap, low, high, ticks, tick_format):
    """Accept a Matplotlib palette name or a sequence of custom colors."""
    if isinstance(cmap, (tuple, list)):
        cmap = LinearSegmentedColormap.from_list("custom", cmap)
    image = ax.imshow(values, cmap=cmap, vmin=low, vmax=high, aspect="auto")
    bar = ax.figure.colorbar(image, ax=ax, fraction=.04, pad=.025, ticks=ticks, format=tick_format)
    bar.outline.set_visible(False)
    bar.ax.tick_params(length=0, labelsize=9, pad=5)
    return image


def _label_color(image, value):
    """Choose black or white text using the rendered cell's relative luminance."""
    rgb = np.asarray(image.to_rgba(value)[:3])
    linear = np.where(rgb <= .04045, rgb / 12.92, ((rgb + .055) / 1.055) ** 2.4)
    return "black" if linear @ [.2126, .7152, .0722] > .179 else "white"


@plt.rc_context(STYLE)
def plot_weights(models, caption, cmap="RdBu_r"):
    """Plot signed coefficients on a common scale centered on zero."""
    n = len(models)
    fig, ax = plt.subplots(figsize=(12, 1.8 + 1.43 * n))
    fig.subplots_adjust(left=.225, right=.955, bottom=.04, top=1 - 1.46 / fig.get_figheight())
    fig.text(.015, 1 - .32 / fig.get_figheight(), "Finger contributions to the first three PCs",
             fontsize=17, weight="bold")
    fig.text(.015, 1 - .61 / fig.get_figheight(), caption, color="#444444")
    weights = np.vstack([m["weights"][:3] for m in models.values()])
    image = _heatmap(ax, weights, cmap, -1, 1, [-1, -.5, 0, .5, 1], "%g")
    ax.set_xticks(range(9), ["Fx", "Fy", "Fz"] * 3)
    ax.xaxis.tick_top()
    ax.tick_params(length=0, pad=6)
    ax.set_yticks([])
    for spine in ax.spines.values():
        spine.set_visible(False)
    for x, name in zip((1, 4, 7), ("Thumb", "Index", "Middle")):
        ax.annotate(name, (x, -.5), xytext=(0, 29), textcoords="offset points",
                    ha="center", weight="bold", fontsize=12)
    for x in (2.5, 5.5):
        ax.axvline(x, color="white", lw=3)
    for i, (task, model) in enumerate(models.items()):
        ax.text(-3.0, 3*i+1, task, weight="bold", va="center", fontsize=12)
        if i:
            ax.axhline(3*i-.5, color="#999999", lw=1)
        for j in range(3):
            y = 3*i+j
            ax.text(-1.96, y, f"PC{j+1}", va="center")
            ax.text(-.62, y, f"{model['percent'][j]:.1f}%", ha="right", va="center", color="#444444")
            for x, value in enumerate(weights[y]):
                ax.text(x, y, f"{value:+.2f}" if abs(value) >= .005 else "0.00", ha="center", va="center",
                        color=_label_color(image, value), fontsize=10.5)
    return fig


def _accumulated_angle(trial):
    """Read the selected trial's signed rotation at the original Sensor 4 timestamps."""
    angle = read_accumulated_angle(trial["angle_path"])
    angle[:, 0] -= trial["baseline"]
    return angle


@plt.rc_context(STYLE)
def plot_scores(trial, scores, caption, angle_color="#286DB8"):
    """Compare force scores and signed accumulated rotation on a common time axis."""
    angle = _accumulated_angle(trial)
    fig, axes = plt.subplots(5, 1, figsize=(12, 7.4), sharex=True,
                             gridspec_kw={"height_ratios": [.24, 1, 1, 1, 1]})
    fig.subplots_adjust(left=.125, right=.99, top=.86, bottom=.085, hspace=.11)
    fig.text(.015, .95, "Principal component scores and accumulated rotation", weight="bold", fontsize=17)
    fig.text(.015, .90, caption, color="#444444")
    _shade_cycles(axes, trial["cycles"], trial["baseline"])
    time = trial["time"]
    holds = trial.get("holding_intervals", [])
    if len(holds):
        # Break the lines even in full-trial mode, where both sides can be finite.
        midpoints = np.mean(holds, axis=1)
        breaks = np.searchsorted(time, midpoints)
        time = np.insert(time, breaks, midpoints)
        scores = np.insert(np.asarray(scores, dtype=float), breaks, np.nan, axis=0)
        for start, onset in holds:
            for ax in axes[1:]:
                span = ax.axvspan(start, onset, facecolor="#F0AD39", alpha=.33, linewidth=0, zorder=-1)
        fig.legend([span], ["Excluded hold"], loc="center right", bbox_to_anchor=(.99, .905),
                   frameon=False)
    limit = 1.08 * np.nanmax(np.abs(scores[:, :3])) or 1
    for j, ax in enumerate(axes[1:4]):
        ax.plot(time, scores[:, j], lw=1.15, color="#151515")
        ax.set_ylabel(f"PC{j+1}\n(N)")
        ax.set_ylim(-limit, limit)
    rotation = axes[-1]
    rotation.set_ylabel("Accumulated\nangle (°)")
    if np.isfinite(angle[:, 1]).any():
        rotation.plot(angle[:, 0], angle[:, 1], color=angle_color, lw=1.65, label="Accumulated angle")
    else:
        rotation.text(.5, .7, "No recorded accumulated angle", ha="center", transform=rotation.transAxes)
    for ax in axes[1:]:
        ax.axhline(0, lw=.75, color="#777777", zorder=0)
        ax.yaxis.label.set(rotation=0, va="center", ha="center", weight="bold")
        ax.yaxis.set_label_coords(-.093, .5)
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0)
        ax.yaxis.set_major_locator(MaxNLocator(nbins=4, min_n_ticks=3))
        ax.margins(x=0)
    axes[-1].set_xlabel("Time from Sensor 4 baseline (s)", labelpad=8)
    return fig


@plt.rc_context(STYLE)
def plot_transfer(matrix, tasks, k, folds, caption, cmap="YlGnBu"):
    """Plot the fraction of centered held-out variation captured by each task basis."""
    n = len(tasks)
    fig, ax = plt.subplots(figsize=(8.6, 2.1 + .72 * n))
    fig.subplots_adjust(left=.18, right=.935, bottom=.05, top=1 - 1.58 / fig.get_figheight())
    fig.text(.02, 1 - .34 / fig.get_figheight(), "Force variance captured on held-out trials",
             fontsize=17, weight="bold")
    fig.text(.02, 1 - .65 / fig.get_figheight(),
             f"{caption}    /    {k} PCs    /    {folds} folds", color="#444444")
    image = _heatmap(ax, matrix, cmap, 0, 100, [0, 25, 50, 75, 100], "%d%%")
    ax.set(xticks=range(n), xticklabels=tasks, yticks=range(n), yticklabels=tasks)
    ax.xaxis.tick_top()
    ax.set_title("Test task", weight="bold", fontsize=12, pad=12)
    ax.set_ylabel("Training task", weight="bold", labelpad=15)
    ax.tick_params(length=0, pad=8)
    for spine in ax.spines.values():
        spine.set_visible(False)
    for (i, j), value in np.ndenumerate(matrix):
        ax.text(j, i, f"{value:.1f}%", ha="center", va="center", fontsize=13,
                color=_label_color(image, value), weight="bold" if i == j else "normal")
    return fig
