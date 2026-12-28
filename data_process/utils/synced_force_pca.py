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
                      remove_holding=True, include_practice=False, allow_empty=False):
    """Load formal trials and optional practice for one diameter.

    With allow_empty, an absent diameter returns an empty mapping. Missing
    files for a saved recording still raise an error.
    """
    summary = _participant_file(SYNC_DIR, user, "sync_summary.csv")
    folder = summary.parent
    groups = {}
    with summary.open(encoding="utf-8", newline="") as stream:
        for row in csv.DictReader(stream):
            practice = row["trial"] == "Practice"
            if int(row["diameter_mm"]) != diameter_mm or (practice and not include_practice):
                continue
            if row["status"] != "saved":
                print(f"{diameter_mm} mm excluded {row['task']} trial {row['trial']} ({row['status']}): {row['detail']}")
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
    if not groups and not allow_empty:
        scope = "trials" if include_practice else "formal trials"
        raise ValueError(f"No synchronized {scope} for {folder.name} at {diameter_mm} mm")
    return {name: groups[name] for name in ("Roll", "Pitch", "Yaw", "Gait") if name in groups}


STYLE = {"font.family": FONT, "font.size": 11, "axes.spines.top": False, "axes.spines.right": False,
         "figure.facecolor": "white", "axes.facecolor": "white", "axes.edgecolor": "#999999"}


def plot_variance(models, trials, caption, task_colors=None):
    """Compare individual and cumulative variance using a shared task legend."""
    return plot_variance_by_diameter({None: models}, {None: trials}, caption, task_colors)


@plt.rc_context(STYLE)
def plot_variance_by_diameter(models_by_mm, trials_by_mm, caption, task_colors=None):
    """Keep the same task colors, axis limits and row positions across diameters."""
    colors = {"Roll": "#C64941", "Pitch": "#16815F", "Yaw": "#286DB8", "Gait": "#8453A6"}
    if task_colors:
        colors.update(task_colors)
    tasks = [task for task in colors if any(task in models for models in models_by_mm.values())]
    paired = len(models_by_mm) > 1
    count = len(tasks)
    height = (8.8 if paired else 5.85) + .36 * count
    fig = plt.figure(figsize=(14 if paired else 12.8, height))
    fig.text(.025, 1 - .34 / height, "Explained force variance by task", fontsize=18, weight="bold")
    fig.text(.025, 1 - .63 / height, caption, fontsize=11, color="#444444")
    grid = fig.add_gridspec(2 if paired else 1, 2, left=.065, right=.955, top=1 - 1.26 / height,
                            bottom=1 - (7.12 if paired else 4.17) / height, wspace=.21, hspace=.45)
    peak = max(m["percent"][0] for models in models_by_mm.values() for m in models.values())
    limit = min(100, 10 * np.ceil(peak / 10 + .25))
    legend = {}
    for col, (mm, models) in enumerate(models_by_mm.items()):
        bars = fig.add_subplot(grid[0, col])
        curves = fig.add_subplot(grid[1, col] if paired else grid[0, 1])
        left, width = (.019 + .493 * col, .468) if paired else (.025, .95)
        table = fig.add_axes([left, .46 / height, width, (.36 * (count + 1)) / height])
        prefix = f"{mm} mm   ·   " if mm is not None else ""
        _variance_panel(bars, curves, table, models, trials_by_mm[mm], tasks, colors, prefix, limit, paired)
        handles, labels = curves.get_legend_handles_labels()
        legend.update(zip(labels, handles))
    fig.legend([legend[t] for t in tasks], tasks, loc="upper right", bbox_to_anchor=(.985, 1 - .12 / height),
               ncol=count, frameon=False, handlelength=2.6, columnspacing=1.5, fontsize=11)
    fig.text(.025, .16 / height, "K90 and K95 give the fewest components needed to explain 90% and 95% of variance.",
             color="#444444", fontsize=10)
    return fig


def _variance_panel(bars, curves, table, models, trials, tasks, colors, prefix, limit, paired):
    count = len(tasks)
    components = np.arange(1, 10)
    width = .8 / count
    rows = []
    for i, task in enumerate(tasks):
        if task not in models:
            rows.append([task, "No data"])
            continue
        percent = models[task]["percent"]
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
        ax.set_title(prefix + title, loc="left", fontsize=13, weight="bold", pad=11)
        ax.set_xticks(components)
        ax.set_xlabel(label, labelpad=8)
        ax.yaxis.set_major_formatter(PercentFormatter(100, decimals=0))
        ax.spines["left"].set_visible(False)
        ax.tick_params(length=0, pad=6, labelsize=10)
        ax.set_axisbelow(True)
        ax.grid(axis="y", color="#dedede", lw=.7)
    bars.set_xlim(.45, 9.55)
    bars.set_ylim(0, limit)
    curves.set(xlim=(.85, 9.15), ylim=(0, 104), yticks=range(0, 101, 20))
    for level, ls in ((90, "--"), (95, ":")):
        curves.axhline(level, lw=.95, ls=ls, color="#666666", zorder=1)
        curves.annotate(f"{level}%", (1, level), xycoords=curves.get_yaxis_transform(),
                        xytext=(5, 0), textcoords="offset points", va="center", fontsize=9, color="#444444")
    table.set(xlim=(0, 1), ylim=(0, count + 1))
    table.set_axis_off()
    table.axhspan(count, count + 1, color="#eeeeee", lw=0)
    columns = [.018, .205, .335, .466, .593, .72, .85, .955]
    header = ["Task", "Trials", "Samples", "PC1", "PC1–2", "PC1–3", "K90", "K95"]
    for i, row in enumerate([header, *rows]):
        y = count - i
        for x, value in zip(columns, row):
            table.text(x, y + .5, value, ha="left" if x == columns[0] else "center",
                       va="center", fontsize=10 if paired else 11, weight="bold" if not i or x == columns[0] else "normal")
        table.axhline(y, color="#aaaaaa" if not i else "#d4d4d4", lw=.7)


def _heatmap(ax, values, cmap, low, high):
    """Accept a Matplotlib palette name or a sequence of custom colors."""
    if isinstance(cmap, (tuple, list)):
        cmap = LinearSegmentedColormap.from_list("custom", cmap)
    return ax.imshow(values, cmap=cmap, vmin=low, vmax=high, aspect="auto")


def _shared_scale(axes, ticks, tick_format):
    image = axes[0].images[0]
    bar = image.figure.colorbar(image, ax=list(axes), fraction=.04 / len(axes), pad=.018,
                                ticks=ticks, format=tick_format)
    bar.outline.set_visible(False)
    bar.ax.tick_params(length=0, labelsize=9, pad=5)


def _label_color(image, value):
    """Choose black or white text using the rendered cell's relative luminance."""
    rgb = np.asarray(image.to_rgba(value)[:3])
    linear = np.where(rgb <= .04045, rgb / 12.92, ((rgb + .055) / 1.055) ** 2.4)
    return "black" if linear @ [.2126, .7152, .0722] > .179 else "white"


def plot_weights(models, caption, cmap="RdBu_r"):
    """Plot signed coefficients on a common scale centered on zero."""
    return plot_weights_by_diameter({None: models}, caption, cmap)


@plt.rc_context(STYLE)
def plot_weights_by_diameter(models_by_mm, caption, cmap="RdBu_r"):
    """Show the same task rows and one signed color scale for all diameters."""
    tasks = list(dict.fromkeys(task for models in models_by_mm.values() for task in models))
    paired = len(models_by_mm) > 1
    labeled = None not in models_by_mm
    top = 1.82 if labeled else 1.46
    fig, grid = plt.subplots(1, len(models_by_mm), squeeze=False,
                             figsize=(15.4 if paired else 12, top + .34 + 1.43 * len(tasks)))
    fig.subplots_adjust(left=.125 if paired else .225, right=.95, bottom=.04,
                        top=1 - top / fig.get_figheight(), wspace=.22)
    fig.text(.015, 1 - .32 / fig.get_figheight(), "Finger contributions to the first three PCs",
             fontsize=17, weight="bold")
    fig.text(.015, 1 - .61 / fig.get_figheight(), caption, color="#444444")
    for col, (mm, models) in enumerate(models_by_mm.items()):
        ax = grid[0, col]
        if labeled:
            ax.set_title(f"{mm} mm", fontsize=14, weight="bold", pad=54)
        _weight_panel(ax, models, tasks, cmap, show_tasks=col == 0)
    _shared_scale(grid[0], [-1, -.5, 0, .5, 1], "%g")
    return fig


def _weight_panel(ax, models, tasks, cmap, show_tasks):
    weights = np.vstack([models[t]["weights"][:3] if t in models else np.full((3, 9), np.nan)
                         for t in tasks])
    image = _heatmap(ax, weights, cmap, -1, 1)
    ax.set_xticks(range(9), ["Traction", "Lateral", "Normal"] * 3, fontsize=10)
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
    for i, task in enumerate(tasks):
        if show_tasks:
            ax.text(-3.1, 3*i+1, task, weight="bold", va="center", fontsize=12)
        if i:
            ax.axhline(3*i-.5, color="#999999", lw=1)
        if task not in models:
            ax.text(4, 3*i+1, "No data", ha="center", va="center", color="#555555")
            continue
        model = models[task]
        for j in range(3):
            y = 3*i+j
            ax.text(-1.96, y, f"PC{j+1}", va="center", fontsize=10)
            ax.text(-.62, y, f"{model['percent'][j]:.1f}%", ha="right", va="center", color="#444444")
            for x, value in enumerate(weights[y]):
                ax.text(x, y, f"{value:+.2f}" if abs(value) >= .005 else "0.00", ha="center", va="center",
                        color=_label_color(image, value), fontsize=10.5)


def _accumulated_angle(trial):
    """Read the selected trial's signed rotation at the original Sensor 4 timestamps."""
    angle = read_accumulated_angle(trial["angle_path"])
    angle[:, 0] -= trial["baseline"]
    return angle


def _plot_score_column(axes, trial, scores, angle_color, limit):
    """Keep cycle, score and angle data on this recording's own time axis."""
    angle = _accumulated_angle(trial)
    _shade_cycles(axes, trial["cycles"], trial["baseline"])
    time = trial["time"]
    holds = trial.get("holding_intervals", [])
    span = None
    if len(holds):
        # Break the lines even in full-trial mode, where both sides can be finite.
        midpoints = np.mean(holds, axis=1)
        breaks = np.searchsorted(time, midpoints)
        time = np.insert(time, breaks, midpoints)
        scores = np.insert(np.asarray(scores, dtype=float), breaks, np.nan, axis=0)
        for start, onset in holds:
            for ax in axes[1:]:
                span = ax.axvspan(start, onset, facecolor="#F0AD39", alpha=.33, linewidth=0, zorder=-1)
    for j, ax in enumerate(axes[1:4]):
        ax.plot(time, scores[:, j], lw=1.15, color="#151515")
        ax.set_ylim(-limit, limit)
    rotation = axes[-1]
    if np.isfinite(angle[:, 1]).any():
        rotation.plot(angle[:, 0], angle[:, 1], color=angle_color, lw=1.65, label="Accumulated angle")
    else:
        rotation.text(.5, .7, "No recorded accumulated angle", ha="center", transform=rotation.transAxes)
    for ax in axes[1:]:
        ax.axhline(0, lw=.75, color="#777777", zorder=0)
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0)
        ax.yaxis.set_major_locator(MaxNLocator(nbins=4, min_n_ticks=3))
        ax.margins(x=0)
    axes[-1].set_xlabel("Time from Sensor 4 baseline (s)", labelpad=8)
    return span


def plot_scores(trial, scores, caption, angle_color="#286DB8"):
    """Compare force scores and signed accumulated rotation on a common time axis."""
    return plot_score_comparison({None: (trial, scores)}, caption, angle_color)


@plt.rc_context(STYLE)
def plot_score_comparison(panels, caption, angle_color="#286DB8"):
    """Plot one column per diameter with shared force and rotation scales."""
    paired = len(panels) > 1
    dense = paired and any(len(trial["cycles"]) > 16 for trial, _ in panels.values())
    fig, grid = plt.subplots(5, len(panels), figsize=(13.6, 7.9) if paired else (12, 7.4),
                             sharex="col", sharey="row", squeeze=False,
                             gridspec_kw={"height_ratios": [.52 if dense else .24, 1, 1, 1, 1]})
    fig.subplots_adjust(left=.105 if paired else .125, right=.99, top=.815 if paired else .86,
                        bottom=.085, hspace=.11, wspace=.08)
    fig.text(.015, .95, "Principal component scores and accumulated rotation", weight="bold", fontsize=17)
    fig.text(.015, .90, caption, color="#444444")
    limit = 1.08 * max(np.nanmax(np.abs(scores[:, :3])) for _, scores in panels.values()) or 1
    hold_span = None
    for axes, (mm, (trial, scores)) in zip(grid.T, panels.items()):
        span = _plot_score_column(axes, trial, scores, angle_color, limit)
        if span is not None:
            hold_span = span
        if mm is not None:
            axes[0].set_title(f"{mm} mm", weight="bold", fontsize=13, pad=9)
        if paired:
            # Short labels keep narrow or failed attempts readable in each column.
            cycles = trial["cycles"]
            rows = 4 if dense else 2 if len(cycles) > 5 else 1
            for i, (label, cycle) in enumerate(zip(axes[0].texts, cycles)):
                if not cycle["failed"]:
                    label.set_text(f"C{cycle['successful_cycle_number']}")
                label.set_y(1 - (i % rows + .5) / rows)
                label.set_fontsize(8 if rows > 1 else 10)
    for ax, label in zip(grid[1:, 0], ["PC1\n(N)", "PC2\n(N)", "PC3\n(N)", "Accumulated\nangle (°)"]):
        ax.set_ylabel(label, rotation=0, va="center", ha="center", weight="bold")
        ax.yaxis.set_label_coords(-.16 if paired else -.093, .5)
    if hold_span is not None:
        fig.legend([hold_span], ["Excluded hold"], loc="center right", bbox_to_anchor=(.99, .905),
                   frameon=False)
    return fig


def plot_transfer(matrix, tasks, k, folds, caption, cmap="YlGnBu"):
    """Plot the fraction of centered held-out variation captured by each task basis."""
    return plot_transfer_by_diameter({None: (matrix, tasks, folds)}, k, caption, cmap)


@plt.rc_context(STYLE)
def plot_transfer_by_diameter(panels, k, caption, cmap="YlGnBu"):
    """Show each diameter's held-out results with its own fold count."""
    paired = len(panels) > 1
    n = max(len(tasks) for _, tasks, _ in panels.values())
    fig, grid = plt.subplots(1, len(panels), squeeze=False, figsize=(14 if paired else 9, 2.1 + .72 * n))
    fig.subplots_adjust(left=.1 if paired else .18, right=.94, bottom=.05,
                        top=1 - 1.58 / fig.get_figheight(), wspace=.27)
    fig.text(.02, 1 - .34 / fig.get_figheight(), "Force variance captured on held-out trials",
             fontsize=17, weight="bold")
    fig.text(.02, 1 - .65 / fig.get_figheight(), f"{caption}    /    {k} PCs", color="#444444")
    for ax, (mm, (matrix, tasks, folds)) in zip(grid[0], panels.items()):
        prefix = f"{mm} mm   ·   " if mm is not None else ""
        ax.set_title(f"{prefix}{folds} folds   ·   Test task", weight="bold", fontsize=12, pad=12)
        _transfer_panel(ax, matrix, tasks, cmap)
    _shared_scale(grid[0], [0, 25, 50, 75, 100], "%d%%")
    return fig


@plt.rc_context(STYLE)
def plot_cross_diameter_summary(matrices, folds_by_task, k, caption, cmap="YlGnBu"):
    """Show one held-out 50/80 mm transfer matrix per task on a common scale."""
    count = len(matrices)
    fig, grid = plt.subplots(1, count, squeeze=False, figsize=(max(8.5, 1.8 + 3.35 * count), 4.35))
    fig.subplots_adjust(left=.09 if count > 2 else .16, right=.94, top=.64, bottom=.13, wspace=.38)
    fig.text(.02, .92, "Cross-diameter variance explained within each task", fontsize=17, weight="bold")
    fig.text(.02, .85, f"{caption}    /    {k} {'PC' if k == 1 else 'PCs'}    /    Held-out formal trials",
             color="#444444")
    for col, (task, matrix) in enumerate(matrices.items()):
        ax = grid[0, col]
        ax.set_title(f"{task}   ·   {len(folds_by_task[task])} folds", weight="bold", fontsize=12, pad=12)
        _transfer_panel(ax, matrix, ["50 mm", "80 mm"], cmap,
                        ylabel="Training diameter" if col == 0 else "")
        ax.set_xlabel("Test diameter", weight="bold", labelpad=10)
    _shared_scale(grid[0], [0, 25, 50, 75, 100], "%d%%")
    return fig


@plt.rc_context(STYLE)
def plot_cross_trial_by_diameter(panels, task, k, caption, cmap="YlGnBu"):
    """Plot single-trial transfer for one diameter or ordered (training, test) pairs."""
    paired = len(panels) > 1
    cross_size = isinstance(next(iter(panels)), tuple)
    title = "Cross-diameter variance explained by trial" if cross_size else "Cross-trial variance explained"
    fig, grid = plt.subplots(1, len(panels), squeeze=False, figsize=(15 if paired else 8.5, 7.2))
    fig.subplots_adjust(left=.07 if paired else .12, right=.94 if paired else .91,
                        bottom=.05, top=1 - 1.58 / fig.get_figheight(), wspace=.16)
    fig.text(.02, 1 - .34 / fig.get_figheight(), f"{task}   ·   {title}",
             fontsize=17, weight="bold")
    fig.text(.02, 1 - .65 / fig.get_figheight(),
             f"{caption}    /    {k} {'PC' if k == 1 else 'PCs'}    /    Formal trials only", color="#444444")
    for ax, (mm, matrix) in zip(grid[0], panels.items()):
        heading = f"Train {mm[0]} mm   →   Test {mm[1]} mm" if cross_size else f"{mm} mm   ·   Test trial"
        ax.set_title(heading, weight="bold", fontsize=12, pad=12)
        _transfer_panel(ax, matrix, range(len(matrix)), cmap, ylabel="Training trial", fontsize=9.5,
                        bold_diagonal=not cross_size)
        if not np.isfinite(matrix).any():
            ax.text(.5, .5, "No usable formal trials", transform=ax.transAxes, ha="center", va="center")
    _shared_scale(grid[0], [0, 25, 50, 75, 100], "%d%%")
    return fig


def _transfer_panel(ax, matrix, labels, cmap, *, ylabel="Training task", fontsize=13,
                    bold_diagonal=True, annotate=True):
    n = len(labels)
    image = _heatmap(ax, matrix, cmap, 0, 100)
    ax.set_facecolor("#eeeeee")
    ax.set(xticks=range(n), xticklabels=labels, yticks=range(n), yticklabels=labels)
    ax.xaxis.tick_top()
    ax.set_ylabel(ylabel, weight="bold", labelpad=15)
    ax.tick_params(length=0, pad=8)
    for spine in ax.spines.values():
        spine.set_visible(False)
    if not annotate:
        return
    for (i, j), value in np.ndenumerate(matrix):
        if not np.isfinite(value):
            continue
        ax.text(j, i, f"{value:.1f}%", ha="center", va="center", fontsize=fontsize,
                color=_label_color(image, value), weight="bold" if bold_diagonal and i == j else "normal")


def _user_panel(ax, matrix, users, cmap, ylabel="PC source"):
    """Keep source and target labels in the same order, including missing users."""
    n = len(users)
    _transfer_panel(ax, matrix, users, cmap, ylabel=ylabel, fontsize=12 if n <= 4 else 9,
                    annotate=n <= 12)
    if n > 4:
        ax.tick_params(axis="x", labelrotation=45, labelsize=9)
        ax.tick_params(axis="y", labelsize=9)


@plt.rc_context(STYLE)
def plot_cross_user_summary(matrix, users, cross, within, k, caption, cmap="YlGnBu"):
    """Compare directed transfer at k with the mean curves across PC counts."""
    width = max(4.4, .72 * len(users))
    fig, (heat, curves) = plt.subplots(1, 2, figsize=(width + 8, max(5, 2.5 + .42 * len(users))),
                                     gridspec_kw={"width_ratios": [width, 6]})
    fig.subplots_adjust(left=.095, right=.98, bottom=.15, top=.66 if len(users) <= 4 else .59, wspace=.32)
    fig.text(.02, .92, "Cross-user transfer of synchronized force patterns", weight="bold", fontsize=17)
    fig.text(.02, .85, caption, color="#444444")
    _user_panel(heat, matrix, users, cmap)
    heat.set_title(f"Test user   ·   {k} {'PC' if k == 1 else 'PCs'}", weight="bold", pad=12)
    _shared_scale([heat], [0, 25, 50, 75, 100], "%d%%")

    ranks = np.arange(1, len(cross) + 1)
    curves.set_title("Mean held-out variance explained", loc="left", weight="bold", pad=12)
    curves.axvline(k, color="#999999", lw=1, ls="--")
    for label, values, color, marker in (("Same user", within, "#36536C", "s"),
                                          ("Cross-user", cross, "#087F70", "o")):
        curves.plot(ranks, values, marker=marker, color=color, lw=2, markerfacecolor="white",
                    markeredgewidth=1.5, label=f"{label} at K = {k}   {values[k - 1]:.1f}%")
        curves.plot(k, values[k - 1], marker=marker, color=color, ms=8)
    curves.set(xticks=ranks, xlabel="Number of source PCs", ylim=(0, 104), yticks=range(0, 101, 20))
    curves.yaxis.set_major_formatter(PercentFormatter(100, decimals=0))
    curves.spines[:].set_visible(False)
    curves.tick_params(length=0, pad=6)
    curves.set_axisbelow(True)
    curves.grid(axis="y", color="#dedede", lw=.8)
    curves.legend(loc="lower right", frameon=False, fontsize=10)
    return fig


@plt.rc_context(STYLE)
def plot_cross_user_by_task(matrices, users, folds, mm, k, cmap="YlGnBu"):
    """Show one diameter's task matrices with a shared percentage scale."""
    n = len(users)
    columns = min(len(matrices), 4 if n <= 3 else 2 if n <= 7 else 1)
    rows = (len(matrices) + columns - 1) // columns
    width = max(8, 1.6 + columns * max(3.15, .82 * n + 1.1))
    height = .8 + rows * (1.25 + max(1.65, .48 * n))
    fig, grid = plt.subplots(rows, columns, squeeze=False, figsize=(width, height))
    fig.subplots_adjust(left=1.25 / width, right=1 - .72 / width, bottom=.2 / height,
                        top=1 - (1.55 if n <= 4 else 1.94) / height, wspace=.42, hspace=.7)
    fig.text(.02, 1 - .34 / height, f"{mm} mm   ·   Held-out variance explained by task",
             weight="bold", fontsize=16)
    fig.text(.02, 1 - .64 / height,
             f"{k} {'PC' if k == 1 else 'PCs'}    /    Rows supply the PCs    /    Columns supply the test forces",
             color="#444444")
    for i, (task, matrix) in enumerate(matrices.items()):
        ax = grid.flat[i]
        ax.set_title(f"{task}   ·   {folds[task]} folds", weight="bold", fontsize=12, pad=11)
        _user_panel(ax, matrix, users, cmap, ylabel="PC source" if i % columns == 0 else "")
    for unused in grid.flat[len(matrices):]:
        unused.set_visible(False)
    _shared_scale(grid.ravel(), [0, 25, 50, 75, 100], "%d%%")
    return fig


@plt.rc_context(STYLE)
def plot_cross_user_trials(folds, users, a, b, k):
    """Show the spread of held-out scores in each direction for one user pair."""
    conditions = [key for key, values in folds.items() if np.isfinite(values[0, a, b, k - 1])]
    height = 2.35 + .46 * len(conditions)
    fig, axes = plt.subplots(1, 2, figsize=(12.4, height), sharey=True)
    fig.subplots_adjust(left=.135, right=.975, bottom=.65 / height, top=1 - 1.45 / height, wspace=.12)
    fig.text(.02, 1 - .34 / height, "Variation across held-out trials", fontsize=16, weight="bold")
    fig.text(.02, 1 - .64 / height, f"{k} {'PC' if k == 1 else 'PCs'}    /    "
             "Circles show individual trials. Diamonds show the cross-user mean. Squares show the same-user mean.",
             color="#444444")
    for ax, (source, target) in zip(axes, ((a, b), (b, a))):
        ax.set_title(f"{users[source]} → {users[target]}", weight="bold", pad=10)
        for i, key in enumerate(conditions):
            scores = folds[key][:, :, target, k - 1]
            cross = scores[:, source]
            if i % 2 == 0:
                ax.axhspan(i - .5, i + .5, color="#F3F6F8", lw=0)
            ax.scatter(cross, np.full(len(cross), i), s=32, color="#087F70", alpha=.4)
            ax.plot(cross.mean(), i, "D", color="#087F70", mec="white", ms=9)
            ax.plot(scores[:, target].mean(), i, "s", color="#36536C", mec="white", ms=9)
        ax.set(xlim=(-2, 102), ylim=(len(conditions) - .5, -.5), xlabel="Test variance explained")
        ax.set_yticks(range(len(conditions)), [f"{mm} mm   {task}" for mm, task in conditions])
        ax.xaxis.set_major_formatter(PercentFormatter(100, decimals=0))
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0, pad=7)
        ax.grid(axis="x", color="#dedede", lw=.8)
        ax.set_axisbelow(True)
    return fig
