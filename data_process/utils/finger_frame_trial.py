"""Display one study recording on the acquisition clock used for its cycle boundaries."""

import csv
import json
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.colors import hsv_to_rgb
from matplotlib.font_manager import fontManager
from matplotlib.ticker import MaxNLocator
import numpy as np

from data_process.utils import sync_finger_forces as sync
from data_process.utils.study_data import analysis_directory, cycle_source_interval, read_trial_metadata
from utils.gui.study_io import FINGERS, FORCE_HEADER, active_trial_metadata, participant_directories
from utils.gui.study_model import load_trials


ROOT = Path(__file__).resolve().parents[2]
FONTS = {font.name for font in fontManager.ttflist}
FONT = next(name for name in ("Arial", "Liberation Sans", "DejaVu Sans") if name in FONTS)


def _recording(user, diameter_mm, task, trial):
    """Use the GUI's active attempt, excluding archived recordings and demos."""
    participant = analysis_directory(ROOT / "User_Study_Data", user)
    protocol = load_trials(ROOT / "docs/user_study_docs/Trials_lookup.csv")
    active = list(active_trial_metadata(participant, protocol))
    for spec, path in active:
        number = "Practice" if spec.practice else str(spec.repetition)
        if (spec.diameter_mm == diameter_mm and task.lower() in (spec.task_name.lower(), spec.task)
                and str(trial).lower() == number.lower()):
            meta = read_trial_metadata(path, spec)
            if meta.get("demo") or not meta.get("data_recorded", True):
                raise ValueError(f"No study recording in {path.parent}")
            label = "Practice" if spec.practice else f"Trial {number}"
            title = f"{participant.name}    /    {diameter_mm} mm    /    {spec.task_name}    /    {label}"
            return path.parent, meta, title
    available = sorted({f"{s.diameter_mm} mm {s.task_name}" for s, _ in active})
    raise FileNotFoundError(
        f"No active recording for {participant.name}, {diameter_mm} mm, {task}, trial {trial}. "
        f"Available tasks for this participant: {', '.join(available) or 'none'}."
    )


def _read_series(path, fields, baseline):
    """Keep each stream's original sample times and signed values."""
    with path.open(encoding="utf-8-sig", newline="") as stream:
        header = next(csv.reader(stream), [])
        if not set(fields).issubset(header):
            raise ValueError(f"Expected columns {fields} in {path}")
        columns = [header.index(field) for field in fields]
        data = np.loadtxt(stream, delimiter=",", usecols=columns, ndmin=2)
    if not len(data) or not np.isfinite(data[:, 0]).all():
        raise ValueError(f"Missing samples or invalid timestamps in {path}")
    data[:, 0] -= baseline
    return data


def _exported_trial(user, diameter_mm, task, trial):
    """Find the exact recording used for this participant's synchronized trial."""
    output = analysis_directory(sync.SYNC_DIR, user)
    number = str(trial).strip().lower().removeprefix("trial").strip()
    with (output / "sync_summary.csv").open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            if (row["status"] == "saved" and int(row["diameter_mm"]) == diameter_mm
                    and row["task"].lower() == task.strip().lower() and row["trial"].lower() == number):
                return output, row
    raise ValueError(f"No saved trial matches {output.name}, {diameter_mm} mm, {task}, {trial}. "
                     "Check the size, task and trial in sync_summary.csv.")


@plt.rc_context({"font.family": FONT, "figure.facecolor": "white", "axes.facecolor": "white"})
def plot_sync_trial(user, diameter_mm, task, trial, *, synced):
    """Show native or synchronized forces alongside the recorded cycles and task angle."""
    output, row = _exported_trial(user, diameter_mm, task, trial)
    relative = Path(row["file"])
    baseline = float(row["baseline_source_timestamp_sec"])
    intervals = row["holding_intervals_source_sec"]
    holds = np.asarray(json.loads(intervals or "[]")).reshape(-1, 2) - baseline
    source = relative.parent.with_name(row["source_trial"])
    roots = participant_directories(sync.STUDY_DATA_DIR / output.name)
    folder = next((root / source for root in roots if (root / source).is_dir()), roots[0] / source)
    metadata = folder / "trial_metadata.json"
    meta = json.loads(metadata.read_text(encoding="utf-8")) if metadata.is_file() else {}
    cycles = meta.get("cycle_results", [])
    progress = folder / "rotation_progress.csv"
    angle = _read_series(progress, ("source_timestamp_sec", "angle_deg"), baseline) if progress.is_file() else None

    if synced:
        data = np.loadtxt(output / relative, delimiter=",", skiprows=1, ndmin=2)
        time, forces = data[:, 1], data[:, 2:]
        # Break the plotted lines at removed intervals without changing any CSV samples.
        if len(holds):
            middle = holds.mean(axis=1)
            cuts = np.searchsorted(time, middle)
            time = np.insert(time, cuts, middle)
            forces = np.insert(forces, cuts, np.nan, axis=0)
        series = [(time, xyz) for xyz in np.split(forces, len(FINGERS), axis=1)]
        title = "Synchronized finger forces"
        detail = f"{row['reference']} reference    /    {len(data):,} samples per finger"
    else:
        series = []
        for finger in FINGERS:
            raw = _read_series(folder / "finger_forces" / f"{finger}.csv", FORCE_HEADER, baseline)
            series.append((raw[:, 0], raw[:, 1:]))
        title = "Original finger forces"
        detail = "Native timestamps"
    if not intervals:
        detail += "    /    Holding removal disabled"
    elif not len(holds):
        detail += "    /    No holds detected"
    else:
        detail += f"    /    {int(row['holding_rows']):,} aligned rows removed"

    heights = [0.34 if len(cycles) > 8 else 0.24, 1, 1, 1, 0.9]
    fig, axes = plt.subplots(5, sharex=True, figsize=(13, 8.25),
                             gridspec_kw={"height_ratios": heights})
    fig.subplots_adjust(left=0.105, right=0.98, top=0.87, bottom=0.08, hspace=0.10)
    fig.suptitle(title, x=0.02, y=0.97, ha="left", weight="bold", fontsize=17)
    trial_label = "Practice" if row["trial"] == "Practice" else f"Trial {row['trial']}"
    fig.text(0.02, 0.90, f"{output.name}    /    {diameter_mm} mm    /    {row['task']}    /    "
                         f"{trial_label}    /    {detail}", fontsize=11, color="#404040")
    axes[2].sharey(axes[1])
    axes[3].sharey(axes[1])
    for ax, finger, (t, xyz) in zip(axes[1:4], FINGERS, series):
        for name, values, color in zip(FORCE_HEADER[1:], xyz.T, ("#125b98", "#bf481e", "#08765c")):
            ax.plot(t, values, label=name, color=color, lw=1.1)
        ax.set_ylabel(f"{finger.title()}\n(N)")

    # The angle is a separate recorded signal. Keep it visible across gaps in the force export.
    rotation = axes[-1]
    if angle is not None:
        rotation.plot(angle[:, 0], angle[:, 1], color="#242b3a", lw=1.4, label="Rotation angle")
    else:
        rotation.text(0.5, 0.65, "No recorded rotation angle", ha="center", transform=rotation.transAxes)
    rotation.set_ylabel("Rotation\nangle (°)")
    _shade_cycles(axes, cycles, baseline)
    for ax in axes[1:]:
        for start, onset in holds:
            ax.axvspan(start, onset, facecolor="#f69d0b", alpha=0.40, lw=0, zorder=1, label="Holding")
        ax.yaxis.label.set(rotation=0, ha="left", va="center", weight="bold")
        ax.yaxis.set_label_coords(-0.097, 0.5)
        ax.yaxis.set_major_locator(MaxNLocator(nbins=4, min_n_ticks=3))
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0, pad=5)
        ax.grid(axis="y", lw=0.6, alpha=0.35)
        ax.axhline(0, color="#444444", lw=0.7, alpha=0.6, zorder=0)
    rotation.margins(x=0)
    rotation.set_xlim(left=min(0, rotation.get_xlim()[0]))
    rotation.set_xlabel("Time from trial baseline (s)", labelpad=8)
    handles, labels = axes[1].get_legend_handles_labels()
    fig.legend(handles=list(dict(zip(labels, handles)).values()), loc="upper right",
               bbox_to_anchor=(0.985, 0.985), ncol=4, frameon=False, fontsize=11)
    return fig


def _read_axis_error(path, baseline):
    """Keep invalid steps as NaN so the line breaks where the axis is undefined."""
    with path.open(encoding="utf-8-sig", newline="") as stream:
        samples = [(float(row["source_timestamp_sec"]) - baseline,
                    float(row["axis_error_deg"]) if row["status"] == "valid" and row["axis_error_deg"] else np.nan)
                   for row in csv.DictReader(stream)]
    return np.asarray(samples, dtype=float).reshape(-1, 2)


def _shade_cycles(axes, cycles, baseline):
    band = axes[0]
    band.set_axis_off()
    band.margins(x=0)
    if not cycles:
        band.text(0.5, 0.5, "No recorded cycle intervals", transform=band.transAxes,
                  ha="center", va="center")
        return
    # Regrasp gaps can leave very little room for labels even in short trials.
    stagger = len(cycles) > 8
    compact = stagger or any(
        current["start_source_timestamp_sec"] > previous["end_source_timestamp_sec"]
        for previous, current in zip(cycles, cycles[1:])
    )
    font_size = 8 if stagger else 9 if compact else 10
    for index, cycle in enumerate(cycles):
        start, end = cycle_source_interval(cycle)
        start, end = start - baseline, end - baseline
        failed = cycle["failed"]
        if failed:
            color = "#b6b6b6"
            label = f"F{cycle['attempt_number']}"
        else:
            number = cycle["successful_cycle_number"]
            # Space adjacent hues apart, including in longer practice runs.
            color = hsv_to_rgb(((0.57 + (number - 1) * 0.39) % 1, 0.52, 0.94))
            label = f"C{number}" if compact else f"Cycle {number}    {end - start:.2f} s"
        for ax in axes:
            if start == end:
                ax.axvline(start, color="#555555", linewidth=1, zorder=-2)
                continue
            ax.axvspan(start, end, facecolor=color, alpha=0.46 if ax is band else 0.18,
                       edgecolor="#555555" if failed else "none", linewidth=0,
                       hatch="///" if failed else None, zorder=-2)
        y = (0.75, 0.25)[index % 2] if stagger else 0.5
        band.text((start + end) / 2, y, label, transform=band.get_xaxis_transform(),
                  ha="center", va="center", weight="bold", fontsize=font_size)


@plt.rc_context({"font.family": FONT,
                 "figure.facecolor": "white", "axes.facecolor": "white"})
def plot_finger_forces(user, diameter_mm, task, trial):
    """Plot forces, task rotation and rotation-axis error on a shared source-time axis."""
    folder, meta, title = _recording(user, diameter_mm, task, trial)
    baseline = meta["baseline_source_timestamp_sec"]
    forces = {finger: _read_series(folder / "finger_forces" / f"{finger}.csv", FORCE_HEADER, baseline)
              for finger in FINGERS}
    progress = folder / "rotation_progress.csv"
    angle = _read_series(progress, ("source_timestamp_sec", "angle_deg"), baseline) if progress.is_file() else None
    error_path = folder / "rotation_axis_error.csv"
    errors = _read_axis_error(error_path, baseline) if error_path.is_file() else None
    quality = meta.get("rotation_cycle_quality", {})
    threshold = quality.get("axial_error_threshold_deg") if quality.get("enabled", True) else None
    releases = [e["source_timestamp_sec"] - baseline for e in meta.get("object_release_events", [])
                if e.get("source_timestamp_sec") is not None]
    cycles = meta.get("cycle_results", [])
    notes = []
    if any(c["failed"] for c in cycles):
        notes.append("F = failed attempt")
    if meta.get("manual_cycles"):
        notes.append(f"{meta['manual_cycles']} manual count(s) without intervals")
    if meta.get("result") != "completed":
        notes.append(f"Status: {meta.get('result', 'unknown')}")

    heights = [0.23, 1, 1, 1]
    if angle is not None:
        heights.append(0.65)
    if errors is not None:
        heights.append(0.85)
    fig, axes = plt.subplots(len(heights), sharex=True, figsize=(13, 7 + 1.2 * (len(heights) - 4)),
                             gridspec_kw={"height_ratios": heights})
    fig.subplots_adjust(left=0.105, right=0.985, top=0.87, bottom=0.09, hspace=0.08)
    fig.text(0.02, 0.95, "Finger-frame forces", weight="bold", fontsize=18)
    fig.text(0.02, 0.905, "    |    ".join([title, *notes]), fontsize=11, color="#414141")

    styles = [("#154a77", "-"), ("#9a4119", "--"), ("#1c1c1c", "-")]
    low = min(0, *(np.nanmin(data[:, 1:]) for data in forces.values()))
    high = max(0, *(np.nanmax(data[:, 1:]) for data in forces.values()))
    pad = max((high - low) * 0.08, 0.01)
    for ax, (finger, data) in zip(axes[1:4], forces.items()):
        for column, (name, (color, style)) in enumerate(zip(FORCE_HEADER[1:], styles), 1):
            ax.plot(data[:, 0], data[:, column], label=name, color=color, ls=style, lw=1.25)
        ax.set_ylim(low - pad, high + pad)
        ax.set_ylabel(f"{finger.title()}\n(N)")
    handles, _ = axes[1].get_legend_handles_labels()
    if angle is not None:
        axes[4].plot(angle[:, 0], angle[:, 1], color="#383838", lw=1.2)
        axes[4].set_ylabel("Rotation\n(°)")
    if errors is not None:
        ax = axes[-1]
        ax.set_ylabel("Rotation\naxis error\n(°)")
        ax.set_ylim(-3, 93)
        ax.plot(errors[:, 0], errors[:, 1], lw=0.9, color="#202020", label="Axis error")
        if not np.isfinite(errors[:, 1]).any():
            ax.text(0.5, 0.75, "No valid rotation axes", ha="center", transform=ax.transAxes)
        if threshold is not None:
            handles.append(ax.axhline(threshold, color="#8a1835", lw=1.4, ls="-.",
                                      label=f"Axis threshold ({threshold:g}°)"))
    if releases:
        flags, = axes[0].plot(releases, [0.5] * len(releases), "v", color="#232323",
                              transform=axes[0].get_xaxis_transform(), label="Release flag")
        handles.append(flags)
        for ax in axes[1:]:
            ax.vlines(releases, 0, 1, transform=ax.get_xaxis_transform(),
                      linewidth=1, linestyle=":", color="#333333", alpha=0.5)
    fig.legend(handles=handles, loc="upper right", bbox_to_anchor=(0.99, 0.974),
               ncol=len(handles), frameon=False, fontsize=11, handlelength=2.7, borderaxespad=0)
    for ax in axes[1:]:
        ax.yaxis.label.set(rotation=0, ha="left", va="center", weight="bold", fontsize=11)
        ax.yaxis.set_label_coords(-0.098, 0.5)
        ax.yaxis.set_major_locator(MaxNLocator(nbins=4, min_n_ticks=3))
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0, pad=5, labelsize=10)
        ax.grid(axis="y", lw=0.5, color="#454545", alpha=0.17)
        ax.axhline(0, color="#414141", lw=0.7, alpha=0.55, zorder=0)
        ax.margins(x=0)
    if errors is not None:
        axes[-1].set_yticks([0, 30, 60, 90])
    _shade_cycles(axes, cycles, baseline)
    axes[-1].xaxis.set_major_locator(MaxNLocator(nbins=10))
    axes[-1].set_xlabel("Time from trial baseline (s)", fontsize=11, labelpad=9)
    return fig
