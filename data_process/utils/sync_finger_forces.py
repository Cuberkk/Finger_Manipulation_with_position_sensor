"""Synchronize active study recordings without modifying the source files."""

import csv
import json
from pathlib import Path
import shutil
from tempfile import NamedTemporaryFile

import numpy as np

from data_process.utils.cycle_holding import trim_cycle_holds
from data_process.utils.study_data import analysis_directory, read_trial_metadata
from utils.diagnostics.study_recording import read_stream
from utils.gui.study_io import FINGERS, FORCE_HEADER, POSE_FILES, POSE_HEADER, active_trial_metadata
from utils.gui.study_model import load_trials
from utils.paths import PROJECT_ROOT, STUDY_DATA_DIR


SYNC_DIR = PROJECT_ROOT / "data_process" / "SyncedData"
PROTOCOL = PROJECT_ROOT / "docs" / "user_study_docs" / "Trials_lookup.csv"
MAX_FORCE_GAP_SEC = 0.05  # Same gap threshold as the offline recording audit.
SYNC_HEADER = ("source_timestamp_sec", "time_from_baseline_sec",
               *(f"{finger}_{axis}" for finger in FINGERS for axis in FORCE_HEADER[1:]))
SUMMARY_HEADER = (
    "diameter_mm", "task", "trial", "status", "reference",
    "thumb_hz", "index_hz", "middle_hz", "sensor4_hz",
    "reference_rows", "synced_rows", "rows_with_missing_force",
    "baseline_source_timestamp_sec", "first_time_sec", "last_time_sec", "file", "detail",
    "holding_rows", "holding_intervals_source_sec", "source_trial",
)


def synchronize_streams(forces, sensor4_timestamps, baseline):
    """Return the time columns and nine forces, the slowest stream and observed rates."""
    # In a tie prefer the object pose, then thumb, index and middle in that order.
    times = {"sensor4": sensor4_timestamps, **{f: forces[f][:, 0] for f in FINGERS}}
    for name, t in times.items():
        if len(t) < 2 or not np.isfinite(t).all() or not (np.diff(t) > 0).all():
            raise ValueError(f"{name} requires at least two finite, strictly increasing timestamps")
    rates = {name: (len(t) - 1) / (t[-1] - t[0]) for name, t in times.items()}
    reference = min(rates, key=rates.get)
    source = times[reference]
    start = max(t[0] for t in times.values())
    end = min(t[-1] for t in times.values())
    target = source[(source >= start) & (source <= end)]
    if not len(target):
        raise ValueError("No reference samples in the common time interval")

    columns = [target, target - baseline]
    for finger in FINGERS:
        t = times[finger]
        xyz = forces[finger][:, 1:4]
        if finger == reference:
            values = xyz[(t >= start) & (t <= end)]
        else:
            values = np.column_stack([np.interp(target, t, component) for component in xyz.T])
            # Keep the reference timeline intact without fabricating force across a dropout.
            for i in np.flatnonzero(np.diff(t) > MAX_FORCE_GAP_SEC):
                values[(target > t[i]) & (target < t[i + 1])] = np.nan
        columns.append(values)
    return np.column_stack(columns), reference, rates


def _write_csv(path, header, rows):
    """Replace an existing derived file only after all its new rows have been written."""
    path.parent.mkdir(parents=True, exist_ok=True)
    stream = NamedTemporaryFile(mode="w", dir=path.parent, delete=False,
                                encoding="utf-8", newline="")
    temporary = Path(stream.name)
    try:
        with stream:
            writer = csv.writer(stream, lineterminator="\n")
            writer.writerow(header)
            writer.writerows(rows)
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def _sync_recording(folder, meta, destination, remove_holding):
    schema = meta["finger_force_schema"]
    if (schema["coordinate_frame"] != "finger" or not schema["bias_applied"]
            or schema["units"]["force"] != "N"):
        raise ValueError("Expected bias-corrected finger-frame forces in N")
    forces = {f: read_stream(folder / "finger_forces" / f"{f}.csv", FORCE_HEADER,
                             meta["recorded_counts"][f]) for f in FINGERS}
    sensor4 = read_stream(folder / "polhemus_sensors_poses" / POSE_FILES[None],
                          POSE_HEADER, meta["pose_recorded_counts"]["sensor4"])[:, 0]
    baseline = meta["baseline_source_timestamp_sec"]
    if sensor4[0] != baseline:
        raise ValueError("Sensor 4 first timestamp differs from the trial baseline")
    table, reference, rates = synchronize_streams(forces, sensor4, baseline)
    aligned_rows = len(table)
    intervals = []
    if remove_holding:
        table, intervals = trim_cycle_holds(table, folder / "rotation_axis_error.csv", meta)
        if not len(table):
            raise ValueError("No synchronized rows remain after removing cycle-start holds")
    _write_csv(destination, SYNC_HEADER, table)
    return {
        "status": "saved", "reference": reference,
        **{f"{key}_hz": rate for key, rate in rates.items()},
        "reference_rows": len(sensor4) if reference == "sensor4" else len(forces[reference]),
        "synced_rows": len(table), "rows_with_missing_force": int(np.isnan(table[:, 2:]).any(axis=1).sum()),
        "baseline_source_timestamp_sec": baseline,
        "first_time_sec": table[0, 1], "last_time_sec": table[-1, 1],
        "holding_rows": aligned_rows - len(table),
        "holding_intervals_source_sec": json.dumps(intervals) if remove_holding else "",
    }


def _reset_output(participant):
    """Clear only this participant's derived files before writing a fresh export."""
    output = SYNC_DIR / participant.name
    target = output.resolve()
    if SYNC_DIR.is_symlink() or output.is_symlink():
        raise ValueError(f"Unsafe synchronization output directory: {output}")
    for source in (STUDY_DATA_DIR.resolve(), participant.resolve()):
        if target.is_relative_to(source) or source.is_relative_to(target):
            raise ValueError(f"Synchronization output overlaps the original recordings: {output}")
    if output.exists():
        shutil.rmtree(output)
    output.mkdir(parents=True)
    return output


def synchronize_user(user, include_practice=True, *, remove_holding=True):
    """Replace one participant's export with the latest active recordings."""
    participant = analysis_directory(STUDY_DATA_DIR, user)
    active = [(spec, path) for spec, path in active_trial_metadata(participant, load_trials(PROTOCOL))
              if include_practice or not spec.practice]
    if not active:
        raise FileNotFoundError(f"No matching active recordings in {participant}")

    output = _reset_output(participant)
    summary = []
    for spec, path in sorted(active, key=lambda pair: pair[1]):
        trial = "Practice" if spec.practice else f"Trial{spec.repetition}"
        relative = Path(f"{spec.diameter_mm}mm") / spec.task_name / trial / "synced_forces.csv"
        row = {"diameter_mm": spec.diameter_mm, "task": spec.task_name,
               "trial": "Practice" if spec.practice else spec.repetition,
               "source_trial": path.parent.name}
        try:
            meta = read_trial_metadata(path, spec)
            if meta["demo"] or not meta["data_recorded"] or meta["result"] != "completed":
                row.update(status="skipped", detail="Not a completed live recording")
            elif meta.get("write_error"):
                raise ValueError(meta["write_error"])
            else:
                row.update(_sync_recording(path.parent, meta, output / relative, remove_holding))
                row["file"] = relative.as_posix()
        except (OSError, KeyError, ValueError, TypeError) as exc:
            row.update(status="error", detail=f"{path.parent.name}: {exc}")
        summary.append(row)
    _write_csv(output / "sync_summary.csv", SUMMARY_HEADER,
               ([row.get(key, "") for key in SUMMARY_HEADER] for row in summary))
    return output, summary
