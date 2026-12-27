"""Display one study recording on the acquisition clock used for its cycle boundaries."""

import csv
import json
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.colors import hsv_to_rgb
from matplotlib.font_manager import fontManager
from matplotlib.ticker import MaxNLocator
import numpy as np

from utils.gui.study_io import FINGERS, FORCE_HEADER, active_trial_metadata, participant_directory
from utils.gui.study_model import load_trials


ROOT = Path(__file__).resolve().parents[2]
FONTS = {font.name for font in fontManager.ttflist}
FONT = next(name for name in ("Arial", "Liberation Sans", "DejaVu Sans") if name in FONTS)


def _recording(user, diameter_mm, task, trial):
    """Use the GUI's active attempt, excluding archived recordings and demos."""
    participant = participant_directory(ROOT / "User_Study_Data", user)
    protocol = load_trials(ROOT / "docs/user_study_docs/Trials_lookup.csv")
    active = list(active_trial_metadata(participant, protocol))
    for spec, path in active:
        number = "Practice" if spec.practice else str(spec.repetition)
        if (spec.diameter_mm == diameter_mm and task.lower() in (spec.task_name.lower(), spec.task)
                and str(trial).lower() == number.lower()):
            meta = json.loads(path.read_text(encoding="utf-8"))
            if meta.get("demo") or not meta.get("data_recorded", True):
                raise ValueError(f"No study recording in {path.parent}")
            if meta.get("trial") != vars(spec) or meta.get("participant_directory") != path.parents[3].name:
                raise ValueError(f"Trial metadata does not match the selection in {path}")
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


def _read_axis_error(path, baseline):
    """Keep invalid steps as NaN so the line breaks where the axis is undefined."""
    with path.open(encoding="utf-8-sig", newline="") as stream:
        samples = [(float(row["source_timestamp_sec"]) - baseline,
                    float(row["axis_error_deg"]) if row["status"] == "valid" and row["axis_error_deg"] else np.nan)
                   for row in csv.DictReader(stream)]
    return np.asarray(samples, dtype=float).reshape(-1, 2)


def cycle_source_interval(cycle):
    """A finger can lose contact between the arming pose and the next pose."""
    start, end = cycle["start_source_timestamp_sec"], cycle["end_source_timestamp_sec"]
    instant_loss = (start == end and cycle["failed"]
                    and cycle.get("failure_reason") == "micro_finger_gaiting")
    if not np.isfinite([start, end]).all() or (end <= start and not instant_loss):
        raise ValueError(f"Invalid cycle interval ({start}, {end})")
    return start, end


def _shade_cycles(axes, cycles, baseline):
    band = axes[0]
    band.set_axis_off()
    band.margins(x=0)
    if not cycles:
        band.text(0.5, 0.5, "No recorded cycle intervals", transform=band.transAxes,
                  ha="center", va="center")
        return
    for cycle in cycles:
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
            label = f"C{number}" if len(cycles) > 8 else f"Cycle {number}    {end - start:.2f} s"
        for ax in axes:
            if start == end:
                ax.axvline(start, color="#555555", linewidth=1, zorder=-2)
                continue
            ax.axvspan(start, end, facecolor=color, alpha=0.46 if ax is band else 0.18,
                       edgecolor="#555555" if failed else "none", linewidth=0,
                       hatch="///" if failed else None, zorder=-2)
        band.text((start + end) / 2, 0.5, label, transform=band.get_xaxis_transform(),
                  ha="center", va="center", weight="bold", fontsize=9 if len(cycles) > 8 else 10)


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
