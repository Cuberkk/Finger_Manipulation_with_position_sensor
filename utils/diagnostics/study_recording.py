"""Read-only checks for live GUI recordings. Run after the writer has finished.

Run python -m utils.diagnostics.study_recording User_Study_Data/User01
or pass a single trial directory. Review flags do not exclude or edit trials.
"""

import argparse
from collections import Counter
import csv
from datetime import datetime
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from utils.gui.study_io import (
    AXIS_ERROR_HEADER, FORCE_HEADER, FT_HEADER, POSE_FILES, POSE_HEADER, SENSORS,
    participant_directories, participant_directory,
)
from utils.gui.study_model import TrialSpec
from utils.paths import STUDY_DATA_DIR


def require(ok, message):
    if not ok:
        raise ValueError(message)


def read_stream(path, header, count):
    with path.open(encoding="utf-8", newline="") as stream:
        require(next(csv.reader(stream), []) == list(header), f"{path.name} header mismatch")
        data = np.loadtxt(stream, delimiter=",", ndmin=2, comments=None)
    require(len(data) >= 2 and data.shape == (count, len(header)),
            f"{path.name} contains {len(data)} rows, expected {count} and at least two samples")
    require(np.isfinite(data).all(), f"{path.name} contains nonfinite data")
    require(data[0, 0] > 0 and (np.diff(data[:, 0]) > 0).all(),
            f"{path.name} timestamps repeat, go backwards or are invalid")
    return data


def rotation(matrix, name):
    r = np.asarray(matrix, dtype=float)
    require(r.shape == (3, 3) and np.allclose(r.T @ r, np.eye(3), atol=1e-6, rtol=0)
            and abs(np.linalg.det(r) - 1) < 1e-6, f"Invalid rotation in {name}")
    return r


def check_cycles(folder, meta, obj, alignment, task_axis):
    cycles = [c for c in meta["cycle_results"] if not c["failed"]]
    manual = meta["manual_cycles"]
    require(len(cycles) + manual == meta["completed_cycles"] >= meta["target_cycles"] > 0,
            "Successful cycle counts disagree")
    require(len(meta["cycle_results"]) - len(cycles) == meta["failed_cycle_count"],
            "Failed cycle counts disagree")
    with (folder / "rotation_progress.csv").open(newline="") as stream:
        progress = list(csv.DictReader(stream))
    with (folder / "rotation_axis_error.csv").open(newline="") as stream:
        reader = csv.DictReader(stream)
        require(reader.fieldnames == list(AXIS_ERROR_HEADER), "Unexpected axis-error header")
        axis = list(reader)
    require(progress and axis, "Missing rotation data")
    require(sum(row["phase"] == "manual_cycle" for row in progress) == manual,
            "Manual cycle count disagrees with progress")
    times = set(obj[:, 0])
    axis_times = [float(row["source_timestamp_sec"]) for row in axis]
    require(set(axis_times) <= times and (np.diff(axis_times) > 0).all(),
            "Axis samples do not match the object poses")
    progress_times = {float(row["source_timestamp_sec"]) for row in progress}
    previous = obj[0, 0]
    for c in cycles:
        start, end = c["start_source_timestamp_sec"], c["end_source_timestamp_sec"]
        require(previous <= start < end and start in times and end in progress_times and end in times,
                "Invalid automatic cycle boundaries")
        previous = end
    if not manual and not meta["tracking_interruptions"] and not meta["neutral_reset_events"]:
        require(axis_times == [float(row["source_timestamp_sec"]) for row in progress],
                "Progress and rotation timestamps disagree")
        counts = np.array([int(row["completed_cycles"]) for row in progress])
        require(np.array_equal(np.array(axis_times)[np.diff(np.r_[0, counts]) > 0],
                               [c["end_source_timestamp_sec"] for c in cycles]),
                "Progress and cycle completion times disagree")
        if meta["incremental_angle_continuous"]:
            # Baseline and measured rows only. A few trailing poses can arrive after completion.
            indices = np.r_[0, np.searchsorted(obj[:, 0], axis_times)]
            poses = Rotation.from_quat(obj[indices, 1:5]) * Rotation.from_matrix(alignment)
            q = (poses[:-1].inv() * poses[1:]).as_quat()
            angles = np.rad2deg(2 * np.arctan2(q[:, "xyz".index(task_axis)], q[:, 3]))
            steps = (angles + 180) % 360 - 180
            require(np.allclose(steps, [float(row["step_angle_deg"]) for row in axis], atol=1e-6, rtol=0)
                    and np.allclose(np.cumsum(steps), [float(row["angle_deg"]) for row in progress],
                                    atol=1e-6, rtol=0), "Sensor 4 and saved rotation disagree")
    return cycles


def audit(folder):
    meta = json.loads((folder / "trial_metadata.json").read_text(encoding="utf-8"))
    require(meta.get("result") == "completed" and meta.get("data_recorded") is True
            and meta.get("demo") is False and meta.get("force_source") == "live"
            and not meta.get("write_error"), "Not a completed live recording")
    spec = TrialSpec(**meta["trial"])
    root = folder.parents[2]
    stem = "Practice" if spec.practice else f"Trial{spec.repetition}"
    require(meta["trial_lookup"] == spec.lookup_fields and folder.name.startswith(stem + "_")
            and folder.parent.name == spec.task_name and folder.parents[1].name == f"{spec.diameter_mm}mm"
            and root in participant_directories(participant_directory(root.parent, meta["user_number"])),
            "Participant, object, task or trial identity mismatch")
    session = Path(meta["session_metadata_file"])
    require(session.parts[:1] == ("SessionMetadata",) and ".." not in session.parts, "Invalid session path")
    sess = json.loads((root / session).read_text(encoding="utf-8"))
    require(sess["user_number"] == meta["user_number"] and meta["trial"] in sess["trials"],
            "Trial does not match session")
    bias = json.loads((folder / "force_pose_biases.json").read_text(encoding="utf-8"))
    require(bias == meta["force_bias"] and bias["finger_frames"] == meta["finger_frame_calibration"],
            "Calibration snapshots disagree")
    require(all(s == SENSORS for s in (bias["sensors"], meta["sensor_mapping"],
                meta["raw_force_schema"]["sensors"], meta["finger_force_schema"]["sensors"]))
            and meta["raw_force_schema"]["bias_applied"] is False
            and meta["finger_force_schema"]["bias_applied"] is True
            and meta["raw_force_schema"]["units"]["torque"] == "N·mm"
            and meta["raw_force_schema"]["units"]["force"] == "N"
            and meta["pose_schema"]["quaternion_order"] == "xyzw"
            and meta["pose_schema"]["units"]["position"] == "m", "Unexpected mapping, axes or units")
    alignment = rotation(meta["object_to_sensor4_matrix"], "object_to_sensor4_matrix")
    transform = meta.get("configured_object_from_sensor4_mm")
    if transform is not None:
        h = np.asarray(transform, dtype=float)
        require(h.shape == (4, 4) and np.isfinite(h).all() and np.allclose(h[3], [0, 0, 0, 1])
                and np.allclose(h[:3, :3], alignment.T), "Invalid object center transform")
    flags = list(meta["quality_issues"])
    if meta["writer_queue_overflows"] or meta["force_release_event_drops"]:
        flags.append("queue overflow")
    if meta["manual_cycles"]:
        flags.append("manual cycle without automatic boundaries")
    if meta["object_release_count"]:
        flags.append("object release")
    streams, poses = {}, {}
    for finger, filename in POSE_FILES.items():
        key = finger or "sensor4"
        pose = read_stream(folder / "polhemus_sensors_poses" / filename, POSE_HEADER,
                           meta["pose_recorded_counts"][key])
        require(np.allclose(np.linalg.norm(pose[:, 1:5], axis=1), 1, atol=1e-6, rtol=0),
                f"{key} has a non-unit quaternion")
        streams["pose_" + key] = pose[:, 0]
        poses[key] = Slerp(pose[:, 0], Rotation.from_quat(pose[:, 1:5]))
        if finger is None:
            require(pose[0, 0] == meta["baseline_source_timestamp_sec"] and
                    np.allclose(pose[0, 1:5], meta["baseline_xyzw"]), "Sensor 4 baseline mismatch")
            cycles = check_cycles(folder, meta, pose, alignment, spec.axis)
    raw, matched, start, end = {}, 0, -np.inf, np.inf
    mounts = True
    for finger, sensor in SENSORS.items():
        frame = bias["finger_frames"][str(sensor)]
        require(frame["generation"] > 0 and frame["finger_frame"] == finger
                and frame["sensor_frame"] == f"sensor{sensor}", f"{finger} calibration missing or mislabeled")
        calibration = rotation(frame["finger_from_sensor"], finger)
        if "sensor4_from_ati_rotation" in frame:
            rotation(frame["sensor4_from_ati_rotation"], finger)
        else:
            mounts = False
        offset = np.asarray(bias["biases"][str(sensor)], dtype=float)
        require(offset.shape == (6,) and np.isfinite(offset).all(), f"{finger} invalid tare")
        r = read_stream(folder / "raw_forces" / f"{finger}_raw_force.csv", FT_HEADER,
                        meta["raw_recorded_counts"][finger])
        f = read_stream(folder / "finger_forces" / f"{finger}.csv", FORCE_HEADER,
                        meta["recorded_counts"][finger])
        raw[finger] = streams["raw_" + finger] = r[:, 0]
        streams["force_" + finger] = f[:, 0]
        t, i, j = np.intersect1d(r[:, 0], f[:, 0], assume_unique=True, return_indices=True)
        require(len(t) > 1, f"{finger} has no paired force interval")
        corrected = r[i, 1:4] - offset[:3]
        require(np.allclose(np.linalg.norm(corrected, axis=1),
                            np.linalg.norm(f[j, 1:], axis=1), atol=1e-6, rtol=0),
                f"{finger} corrected and transformed force magnitudes disagree")
        if "sensor4_from_ati_rotation" in frame:
            tp, to = streams["pose_" + finger], streams["pose_sensor4"]
            valid = (t >= max(tp[0], to[0])) & (t <= min(tp[-1], to[-1]))
            require(valid.any(), f"No poses at {finger} force times")
            # The bridge polls latest TF. Its interpolation can differ slightly from online TF.
            times = t[valid]
            mapping = (Rotation.from_matrix(calibration) * poses[finger](times).inv()
                       * poses["sensor4"](times) * Rotation.from_matrix(frame["sensor4_from_ati_rotation"]))
            error = mapping.apply(corrected[valid]) - f[j[valid], 1:]
            rms = np.sqrt(np.mean(np.sum(error ** 2, axis=1)))
            if rms > .05:
                flags.append(f"{finger} force replay RMS {rms:.3f} N")
        matched += len(t)
        if (np.diff(i) > 1).any() or (np.diff(j) > 1).any():
            flags.append(f"{finger} missing interior force pairs")
        start, end = max(start, t[0]), min(end, t[-1])
    for key, t in streams.items():
        if meta.get("stream_timing"):
            stat = meta["stream_timing"][key]
            require(stat["count"] == len(t) and stat["first_source_timestamp_sec"] == t[0]
                    and stat["last_source_timestamp_sec"] == t[-1], f"{key} timing summary mismatch")
        if np.diff(t).max() > .05:
            flags.append(f"{key} gap over 50 ms")
        start, end = max(start, t[0]), min(end, t[-1])
    require(end > start, "Streams have no common time interval")
    spans = [(c["start_source_timestamp_sec"], c["end_source_timestamp_sec"]) for c in cycles]
    cover = [max(0, min(end, b) - max(start, a)) / (b - a) for a, b in spans]
    for c, fraction in zip(cycles, cover):
        if fraction < .95:
            flags.append(f"cycle {c['successful_cycle_number']} overlap {fraction:.2%}")
    # Endpoints screen for clock disagreement. They do not measure physical lag.
    edges = np.array([t[[0, -1]] for t in raw.values()])
    skew = np.ptp(edges, axis=0)
    stop = datetime.fromisoformat(meta["started_utc"]).timestamp() + meta["duration_sec"]
    finish = datetime.fromisoformat(meta["finished_utc"]).timestamp()
    ages = bias["bias_metadata"].get("median_receipt_minus_source_sec")
    if ages and (min(ages.values()) < -.010 or np.ptp(list(ages.values())) > .010):
        flags.append("check clock alignment during tare")
    if skew.max() > .010 or edges[:, 1].max() > stop + .010 or edges[:, 1].max() > finish + .001:
        flags.append("check clocks or stream boundaries")
    if not mounts or transform is None:
        flags.append("incomplete geometry snapshot")
    return dict(flags=flags, matched=matched, cycles=len(cycles), coverage=cover,
                raw_rows=sum(map(len, raw.values())), skew_ms=1000 * skew,
                after_close=edges[:, 1].max() > finish + .001,
                rates={k: (len(t)-1)/(t[-1]-t[0]) for k, t in streams.items()})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, nargs="?", default=STUDY_DATA_DIR)
    parser.add_argument("--practice", action="store_true", help="Also scan practice trials")
    args = parser.parse_args()
    root = args.folder.resolve()
    folders = [root] if (root / "trial_metadata.json").is_file() else sorted(
        p for p in root.rglob("*_*") if p.is_dir()
        and p.name.startswith(("Trial", "Practice_") if args.practice else "Trial")
        and not {"Archive", "demo"}.intersection(p.parts))
    if not folders:
        parser.error("No active trial directories found")
    reports, notes, errors = [], Counter(), 0
    for folder in folders:
        try:
            result = audit(folder)
        except (ValueError, OSError, KeyError, IndexError, TypeError, AttributeError, OverflowError) as exc:
            errors += 1
            print(f"ERROR {folder}  {exc}")
            continue
        reports.append(result)
        notes.update(result["flags"])
        if result["flags"]:
            print(f"REVIEW {folder}  " + " | ".join(result["flags"]))
    print(f"Checked {len(folders)} folders, {errors} errors, {sum(bool(r['flags']) for r in reports)} for review.")
    if reports:
        print(f"Automatic cycles {sum(r['cycles'] for r in reports)}, raw rows {sum(r['raw_rows'] for r in reports)}, "
              f"matched rows {sum(r['matched'] for r in reports)}.")
        print("Median rate (Hz)  " + ", ".join(
            f"{k} {np.median([r['rates'][k] for r in reports]):.1f}" for k in reports[0]["rates"]))
        first, last = np.median([r["skew_ms"] for r in reports], axis=0)
        print(f"Median raw endpoint spread (ms)  first {first:.2f}, last {last:.2f}.")
        print(f"Raw source time later than CSV closure by over 1 ms in {sum(r['after_close'] for r in reports)} trials.")
        for reason, count in notes.most_common():
            print(f"{count:4d}  {reason}")
    return 2 if errors else 1 if notes else 0


if __name__ == "__main__":
    raise SystemExit(main())
