"""ROS acquisition and loss-aware trial storage, independent of Tk's redraw rate."""
from __future__ import annotations

import csv
from copy import deepcopy
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
from numbers import Real
from pathlib import Path
import queue
import re
import threading
import time
from collections import deque

import numpy as np

from utils.gui.force_history import ForceHistory, ForceHistorySample
from utils.gui.force_release import grip_observation
from utils.gui.rest import DEFAULT_POSE_RATE_HZ
from utils.gui.study_model import DEFAULT_NEUTRAL_DEG, normalize_quaternion

FINGERS = ("thumb", "index", "middle")
SENSORS = {"thumb": 1, "index": 3, "middle": 2}
POSE_FRAMES = {None: "sensor4", **{f: f"sensor{s}" for f, s in SENSORS.items()}}
FINGER_BY_POSE_FRAME = {frame: finger for finger, frame in POSE_FRAMES.items()}
POSE_FILES = {None: "s4_raw_object_pose.csv",
              **{f: f"s{s}_raw_{f}_pose.csv" for f, s in SENSORS.items()}}
POSE_HEADER = ("source_timestamp_sec", "qx", "qy", "qz", "qw", "x", "y", "z")
RAW_TOPICS = {f: f"/ERIE_Manipulation/acquisition/wrench_s{s}_uncorrected" for f, s in SENSORS.items()}
FORCE_TOPICS = {f: f"/ERIE_Manipulation/force/force_s{s}_finger{s}" for f, s in SENSORS.items()}
FORCE_HEADER = ("source_timestamp_sec", "Fx", "Fy", "Fz")
FT_HEADER = ("source_timestamp_sec", "Fx", "Fy", "Fz", "Tx", "Ty", "Tz")
AXIS_ERROR_HEADER = (
    "source_timestamp_sec", "elapsed_sec", "step_rotation_deg", "step_angle_deg",
    "accumulated_angle_deg", "axis_x", "axis_y", "axis_z", "axis_error_deg",
    "continuous", "status",
)
STALE_SEC = 0.5
FORCE_BIAS_SERVICE = "/ERIE_Manipulation/force/rebias"
FORCE_BIAS_STATUS_TOPIC = "/ERIE_Manipulation/force/processing_status"
FORCE_BIAS_STATUS_MAX_AGE = 2.0
FORCE_BIAS_ACK_TIMEOUT = 3.0
FINGER_FRAME_BIAS_SERVICES = {
    finger: f"/ERIE_Manipulation/force/frame_bias_s{sensor}" for finger, sensor in SENSORS.items()
}


def utc_now():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def _bias_vectors(values):
    """Validate all three sensor offsets and return independent numeric lists."""
    if values is None:
        return None
    if not isinstance(values, dict) or set(values) != {"1", "2", "3"}:
        raise ValueError("Force bias must include all three sensor offsets.")
    result = {}
    for sensor, vector in values.items():
        if (not isinstance(vector, (list, tuple)) or len(vector) != 6
                or any(type(value) not in (int, float) or not math.isfinite(value)
                       for value in vector)):
            raise ValueError("Force-bias offsets must contain six finite numbers per sensor.")
        result[sensor] = [float(value) for value in vector]
    return result


def _bias_metadata(value):
    if value is not None and not isinstance(value, dict):
        raise ValueError("Force-bias calibration metadata must be an object.")
    # Status arrives as JSON. Reject NaN/Infinity anywhere in the provenance,
    # and detach nested containers before exposing them to callers.
    return json.loads(json.dumps(value, allow_nan=False))


def _finger_frame_records(values):
    if values is None:
        return None
    if not isinstance(values, dict) or set(values) != {"1", "2", "3"}:
        raise ValueError("Finger frame status must describe all three sensors.")
    for finger, sensor in SENSORS.items():
        frame = values[str(sensor)]
        if frame is None:
            continue
        if (not isinstance(frame, dict) or frame.get("sensor_frame") != f"sensor{sensor}"
                or frame.get("finger_frame") != finger
                or type(frame.get("generation")) is not int or frame["generation"] < 0
                or frame.get("translation_m") != [0.0, 0.0, 0.0]):
            raise ValueError("Invalid finger frame identity or translation.")
        for key in ("finger_from_sensor", "sensor4_from_ati_rotation"):
            if key == "sensor4_from_ati_rotation" and key not in frame:
                continue  # Older processors report only the finger offset.
            rotation = np.asarray(frame.get(key), dtype=float)
            if (rotation.shape != (3, 3) or not np.isfinite(rotation).all()
                    or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6, rtol=0)
                    or not math.isclose(float(np.linalg.det(rotation)), 1., abs_tol=1e-6)):
                raise ValueError(f"{key} must be a proper rotation.")
    return _bias_metadata(values)


def force_bias_record(snapshot):
    """Capture an archival copy of the active, freshly confirmed sensor offsets."""
    if (not isinstance(snapshot, dict) or not snapshot.get("available")
            or not snapshot.get("ready") or snapshot.get("pending") or snapshot.get("busy")):
        raise ValueError("A fresh, completed force bias is required before recording.")
    vectors = _bias_vectors(snapshot.get("biases"))
    if vectors is None:
        raise ValueError("Current force-bias offsets are unavailable; update the central processor and retry.")
    if (not isinstance(snapshot.get("processor_id"), str) or not snapshot["processor_id"]
            or type(snapshot.get("generation")) is not int or snapshot["generation"] < 1):
        raise ValueError("Current force-bias identity is unavailable.")
    for field in ("request_id", "status_seq"):
        if type(snapshot.get(field)) is not int or snapshot[field] < 0:
            raise ValueError("Current force-bias transaction identity is unavailable.")
    return {
        "schema_version": 1, "captured_utc": utc_now(),
        **{field: snapshot[field] for field in ("processor_id", "generation", "request_id", "status_seq")},
        "biases": vectors, "bias_metadata": _bias_metadata(snapshot.get("bias_metadata")),
        "fields": list(FT_HEADER[1:]), "units": {"force": "N", "torque": "N·mm"},
        "coordinate_frame": "ati_sensor", "sensors": dict(SENSORS),
        "correction": "corrected = uncorrected - bias",
        "finger_frames": _finger_frame_records(snapshot.get("finger_frames")),
    }


def validate_user(value):
    value = str(value).strip()
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,32}", value):
        raise ValueError("User number must contain 1–32 letters, digits, underscores or hyphens.")
    return value


def unique_directory(parent, stem):
    """Reserve a directory atomically; repeat trials never overwrite earlier data."""
    parent = Path(parent)
    parent.mkdir(parents=True, exist_ok=True)
    for attempt in range(10000):
        path = parent / (stem if not attempt else f"{stem}_{attempt + 1:02d}")
        try:
            path.mkdir()
            return path
        except FileExistsError:
            continue
    raise FileExistsError(f"Too many repeated folders for {stem}")


def participant_directory(root, user):
    """Resolve a participant path without creating it during user selection."""
    identifier = validate_user(user)
    identifier = re.sub(r"^user(?=\d+$)", "", identifier, flags=re.IGNORECASE)
    if identifier.isdigit():
        identifier = str(int(identifier)).zfill(2)
    return Path(root) / f"User{identifier}"


def participant_directories(participant):
    """Look up existing data in the current folder and its former three-digit folder."""
    participant = Path(participant)
    match = re.fullmatch(r"User([0-9]{2})", participant.name)
    if match:
        legacy = participant.with_name(f"User0{match[1]}")
        if legacy.is_dir() and not legacy.is_symlink():
            return participant, legacy
    return (participant,)


def create_session(root, user, when):
    """Reuse a participant root so repeated runs share their trial archive."""
    path = participant_directory(root, user)
    path.mkdir(parents=True, exist_ok=True)
    return path


_TRIAL_DIRECTORY_LOCK = threading.RLock()
_ATTEMPT_TIMESTAMP = re.compile(r"\d{8}_\d{4}(?:\d{2})?(?:_\d{6})?(?:_\d{2,})?")


def trial_reference(trial):
    """Use the lookup's Trial_Number directly, or Practice for its NA value."""
    if trial.practice:
        return "Practice"
    if type(trial.repetition) is not int or trial.repetition < 0:
        raise ValueError("Formal trials require a nonnegative integer Trial_Number.")
    return str(trial.repetition)


def _task_directory(session, trial):
    return Path(session) / f"{trial.diameter_mm}mm" / trial.task_name


def _attempt_stem(reference):
    return "Practice" if reference == "Practice" else f"Trial{reference}"


def active_trial_metadata(participant, trials):
    """Find the latest active attempt for each assigned trial, excluding Archive."""
    folders = participant_directories(participant)
    expected = {(_task_directory(folder, trial), _attempt_stem(trial_reference(trial))): trial
                for trial in trials for folder in folders}
    latest = {}
    for parent in dict.fromkeys(directory for directory, _ in expected):
        if not parent.is_dir():
            continue
        for path in parent.iterdir():
            stem, _, timestamp = path.name.partition("_")
            trial = expected.get((parent, stem))
            if (trial is not None and _ATTEMPT_TIMESTAMP.fullmatch(timestamp)
                    and not path.is_symlink() and path.is_dir()):
                if trial not in latest or path.name > latest[trial].name:
                    latest[trial] = path
    for trial, path in latest.items():
        yield trial, path / "trial_metadata.json"


def _unused_archive_path(parent, stem):
    # All normal GUI recordings use the same lock. An existing directory, file,
    # or dangling symlink always occupies a name and must remain untouched.
    for attempt in range(10000):
        path = parent / (stem if not attempt else f"{stem}_{attempt + 1:02d}")
        if not path.exists() and not path.is_symlink():
            return path
    raise FileExistsError(f"Too many archived folders for {stem}")


def _restore_archived(moved):
    errors = []
    for original, archived in reversed(moved):
        try:
            if original.exists() or original.is_symlink():
                raise FileExistsError(f"Original path is occupied: {original}")
            archived.rename(original)
        except OSError as exc:
            errors.append(f"{archived}: {exc}")
    return errors


def archive_trial_directories(parent, reference):
    """Move previous attempts of one local trial into Archive, without deleting.

    Archive names keep their recording timestamp. If a prior run already used
    that name, append a unique suffix. On a move failure, restore earlier moves
    where possible; any unrecovered directory remains intact in Archive.
    """
    parent = Path(parent)
    prefix = _attempt_stem(str(reference)) + "_"
    with _TRIAL_DIRECTORY_LOCK:
        archive = parent / "Archive"
        archive.mkdir(parents=True, exist_ok=True)
        previous = sorted(
            path for path in parent.iterdir()
            if not path.is_symlink() and path.is_dir() and path.name.startswith(prefix)
            and _ATTEMPT_TIMESTAMP.fullmatch(path.name[len(prefix):])
        )
        moved = []
        try:
            for original in previous:
                destination = _unused_archive_path(archive, original.name)
                original.rename(destination)
                moved.append((original, destination))
        except OSError as exc:
            errors = _restore_archived(moved)
            detail = "; rollback incomplete; preserved archive paths: " + "; ".join(errors) if errors else ""
            raise OSError(f"Could not archive existing trial data{detail}") from exc
        return tuple(moved)


def archive_trial_directory(path: str | Path) -> Path:
    """Archive one closed recording without moving other trial attempts."""
    path = Path(path)
    with _TRIAL_DIRECTORY_LOCK:
        try:
            if path.is_symlink() or not path.is_dir():
                raise OSError("Expected an existing directory, not a symlink.")
            if path.parent.name == "Archive":
                return path
            archive = path.parent / "Archive"
            archive.mkdir(parents=True, exist_ok=True)
            destination = _unused_archive_path(archive, path.name)
            path.rename(destination)
        except OSError as exc:
            raise OSError(f"Could not archive trial directory {path}: {exc}") from exc
        return destination


def create_trial_directory(session, user, trial, when):
    """Archive the prior local trial and reserve its new recording directory."""
    validate_user(user)
    reference = trial_reference(trial)
    parent = _task_directory(session, trial)
    with _TRIAL_DIRECTORY_LOCK:
        moved = archive_trial_directories(parent, reference)
        try:
            # Preserve relative session links by archiving older attempts in their original tree.
            for legacy in participant_directories(session)[1:]:
                previous = _task_directory(legacy, trial)
                if previous.is_dir():
                    moved += archive_trial_directories(previous, reference)
            return unique_directory(parent, f"{_attempt_stem(reference)}_{when:%Y%m%d_%H%M%S_%f}")
        except OSError as exc:
            errors = _restore_archived(moved)
            detail = "; rollback incomplete; preserved archive paths: " + "; ".join(errors) if errors else ""
            raise OSError(f"Could not create the new trial directory{detail}") from exc


@dataclass(frozen=True)
class PoseSample:
    quaternion: tuple
    source_timestamp: float
    arrival: float
    position: tuple = (None, None, None)
    grip_confirmed: bool | None = None


class TrialWriter:
    """Write all incoming samples on one worker, with explicit overflow/error reporting."""
    recording_enabled = True

    def __init__(self, path, metadata, queue_size=150000):
        self.path = Path(path)
        self.metadata = deepcopy(metadata)
        self.metadata["finger_force_schema"] = {
            "schema_version": 1, "calibrated": True, "bias_applied": True,
            "coordinate_frame": "finger", "fields": list(FORCE_HEADER),
            "units": {"force": "N", "timestamp": "Unix seconds"},
            "timestamp_event": "acquisition host read completion",
            "topics": dict(FORCE_TOPICS), "sensors": dict(SENSORS),
        }
        self.metadata["raw_force_schema"] = {
            "schema_version": 2, "calibrated": True, "bias_applied": False,
            "coordinate_frame": "ati_sensor", "fields": list(FT_HEADER),
            "units": {"force": "N", "torque": "N·mm", "timestamp": "Unix seconds"},
            "timestamp_event": "acquisition host read completion",
            "topics": dict(RAW_TOPICS), "sensors": dict(SENSORS),
        }
        self.metadata["pose_schema"] = {
            "schema_version": 2, "fields": list(POSE_HEADER),
            "reference_frame": "polhemus_base", "quaternion_order": "xyzw",
            "units": {"position": "m", "timestamp": "Unix seconds"},
            "frames": {name: POSE_FRAMES[f] for f, name in POSE_FILES.items()},
        }
        self.queue = queue.Queue(maxsize=queue_size)
        self.lock = threading.Lock()
        self.ready = threading.Event()
        self.finished = threading.Event()
        self.stopping = threading.Event()
        self.accepting = True
        self.error = None
        self.counts = {f: 0 for f in FINGERS}
        self.raw_counts = {f: 0 for f in FINGERS}
        self.finger_pose_counts = {f: 0 for f in FINGERS}
        self.pose_count = 0
        self.overflows = 0
        self.result = "recording"
        self.thread = threading.Thread(target=self._run, daemon=True, name="study-csv-writer")
        self.thread.start()

    def add(self, kind, finger, values):
        with self.lock:
            if (not self.accepting or kind not in ("force", "raw", "pose", "progress", "axis_error")
                    or (kind not in ("force", "raw", "pose") and finger is not None)):
                return False
            if kind in ("force", "raw") and (
                    finger not in self.counts or len(values) != (4 if kind == "force" else 7)):
                return False
            if kind == "pose" and (finger not in POSE_FILES or len(values) != len(POSE_HEADER)):
                return False
            try:
                self.queue.put_nowait((kind, finger, tuple(values)))
                return True
            except queue.Full:
                self.overflows += 1
                return False

    def finish(self, result, extra=None):
        with self.lock:
            if self.stopping.is_set() or self.finished.is_set():
                return
            self.accepting = False
            self.result = result
            self.metadata.update(extra or {})
            self.stopping.set()

    def wait(self):
        """Wait for accepted rows, file closes, and final metadata after finish().

        Shutdown must not use a timeout here: abandoning this daemon worker can
        otherwise leave buffered rows or the trial summary unwritten.
        """
        self.thread.join()

    def _run(self):
        files = {}
        writers = {}
        metadata_stream = None
        try:
            # Claim metadata before creating CSVs. A second writer must never
            # replace a previous trial's metadata, even when CSV creation fails.
            metadata_stream = (self.path / "trial_metadata.json").open("x", encoding="utf-8")
            with self.lock:
                initial_metadata = dict(self.metadata)
            metadata_stream.write(json.dumps(initial_metadata, indent=2))
            metadata_stream.flush()
            if initial_metadata.get("force_bias") is not None:
                # Force and finger-frame biases share one immutable snapshot.
                # Never append taring updates or rewrite this file at trial end.
                with (self.path / "force_pose_biases.json").open("x", encoding="utf-8") as stream:
                    json.dump(initial_metadata["force_bias"], stream, indent=2, allow_nan=False)
                    stream.write("\n")
            specs = [(('force', f), f"finger_forces/{f}.csv", FORCE_HEADER) for f in FINGERS]
            specs += [(('raw', f), f"raw_forces/{f}_raw_force.csv", FT_HEADER) for f in FINGERS]
            specs += [(("pose", f), f"polhemus_sensors_poses/{name}", POSE_HEADER) for f, name in POSE_FILES.items()]
            specs += [(("progress", None), "rotation_progress.csv", ("source_timestamp_sec", "elapsed_sec", "angle_deg", "completed_cycles", "phase")),
                      (("axis_error", None), "rotation_axis_error.csv", AXIS_ERROR_HEADER)]
            for key, name, header in specs:
                path = self.path / name
                path.parent.mkdir(exist_ok=True)
                stream = path.open("x", newline="", buffering=65536)
                files[key] = stream
                writers[key] = csv.writer(stream)
                writers[key].writerow(header)
                stream.flush()
            self.ready.set()
            last_flush = time.monotonic()
            while True:
                try:
                    kind, finger, values = self.queue.get(timeout=0.05)
                except queue.Empty:
                    if self.stopping.is_set():
                        break
                    continue
                writers[(kind, finger)].writerow(values)
                if kind == "force":
                    self.counts[finger] += 1
                elif kind == "raw":
                    self.raw_counts[finger] += 1
                elif kind == "pose" and finger is None:
                    self.pose_count += 1
                elif kind == "pose":
                    self.finger_pose_counts[finger] += 1
                if time.monotonic() - last_flush > 1.0:
                    for stream in files.values():
                        stream.flush()
                    last_flush = time.monotonic()
        except Exception as exc:
            self.error = repr(exc)
        finally:
            with self.lock:
                self.accepting = False
                self.stopping.set()
            for stream in files.values():
                try:
                    stream.flush()
                except Exception as exc:
                    self.error = self.error or repr(exc)
                finally:
                    try:
                        stream.close()
                    except Exception as exc:
                        self.error = self.error or repr(exc)
            try:
                summary = {"result": "write_error" if self.error else self.result,
                           "finished_utc": utc_now(), "recorded_counts": dict(self.counts),
                           "raw_recorded_counts": dict(self.raw_counts), "orientation_samples": self.pose_count,
                           "pose_recorded_counts": {**self.finger_pose_counts, "sensor4": self.pose_count},
                           "writer_queue_overflows": self.overflows, "write_error": self.error}
                self.metadata.update(summary)
                if metadata_stream is not None:
                    try:
                        payload = json.dumps(self.metadata, indent=2)
                    except (TypeError, ValueError, OverflowError) as exc:
                        self.error = self.error or repr(exc)
                        summary.update(result="write_error", write_error=self.error)
                        self.metadata.update(summary)
                        # Preserve a readable failure report if caller metadata
                        # contains a value that JSON cannot represent.
                        payload = json.dumps(summary, indent=2)
                    metadata_stream.seek(0)
                    metadata_stream.write(payload)
                    metadata_stream.truncate()
                    metadata_stream.flush()
            except Exception as exc:
                self.error = self.error or repr(exc)
            finally:
                if metadata_stream is not None:
                    try:
                        metadata_stream.close()
                    except Exception as exc:
                        self.error = self.error or repr(exc)
                if self.error:
                    self.metadata.update(result="write_error", write_error=self.error)
                # Always release the GUI's startup/completion gates, including
                # metadata serialization, flush, and close failures.
                self.ready.set()
                self.finished.set()


class PreviewWriter:
    """Track a measurement lifecycle without writing or retaining its samples."""
    recording_enabled = False

    def __init__(self, metadata):
        self.path = None
        self.metadata = dict(metadata)
        self.metadata["data_recorded"] = False
        self.lock = threading.Lock()
        self.ready = threading.Event()
        self.finished = threading.Event()
        self.stopping = threading.Event()
        self.accepting = True
        self.error = None
        self.counts = {finger: 0 for finger in FINGERS}
        self.raw_counts = {finger: 0 for finger in FINGERS}
        self.finger_pose_counts = {finger: 0 for finger in FINGERS}
        self.pose_count = 0
        self.overflows = 0
        self.result = "recording"
        self.ready.set()

    def add(self, kind, finger, values):
        with self.lock:
            if not self.accepting:
                return False
            if kind in ("force", "raw") and (
                    finger not in self.counts or len(values) != (4 if kind == "force" else 7)):
                return False
            if kind == "pose" and (finger not in POSE_FILES or len(values) != len(POSE_HEADER)):
                return False
            if kind == "force" and finger in self.counts:
                self.counts[finger] += 1
            elif kind == "raw" and finger in self.raw_counts:
                self.raw_counts[finger] += 1
            elif kind == "pose" and finger is None:
                self.pose_count += 1
            elif kind == "pose":
                self.finger_pose_counts[finger] += 1
            elif kind not in ("progress", "axis_error") or finger is not None:
                return False
            return True

    def finish(self, result, extra=None):
        with self.lock:
            if self.stopping.is_set() or self.finished.is_set():
                return
            self.accepting = False
            self.stopping.set()
            self.result = result
            self.metadata.update(extra or {})
            self.metadata.update(
                result=result, finished_utc=utc_now(), data_recorded=False,
                recorded_counts=dict(self.counts), raw_recorded_counts=dict(self.raw_counts),
                orientation_samples=self.pose_count, writer_queue_overflows=0, write_error=None,
                pose_recorded_counts={**self.finger_pose_counts, "sensor4": self.pose_count},
            )
            self.finished.set()

    def wait(self):
        """Preview completion is synchronous and owns no worker to join."""


class ROSBridge:
    """Own ROS callbacks on a worker; Tk reads snapshots and bounded histories."""
    def __init__(self, demo, events, pose_rate=DEFAULT_POSE_RATE_HZ, *, release_force_threshold_n=0.5,
                 sensor4_only=False):
        if isinstance(release_force_threshold_n, bool) or not isinstance(release_force_threshold_n, Real):
            raise ValueError("Release force threshold must be a finite positive number in N.")
        try:
            release_force_threshold_n = float(release_force_threshold_n)
        except (ValueError, OverflowError) as exc:
            raise ValueError("Release force threshold must be a finite positive number in N.") from exc
        if not math.isfinite(release_force_threshold_n) or release_force_threshold_n <= 0:
            raise ValueError("Release force threshold must be a finite positive number in N.")
        self.demo = demo
        self.sensor4_only = demo and sensor4_only
        self.events = events
        self.pose_rate = pose_rate
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.values = {(kind, f): None for kind in ("raw", "force") for f in FINGERS}
        self.times = {key: 0.0 for key in self.values}
        self.rates = {key: deque(maxlen=120) for key in self.values}
        self.invalid = {key: 0 for key in self.values}
        self.gaps = {key: 0 for key in self.values}
        self.force_history = ForceHistory(
            (kind, finger) for kind in ("raw", "force") for finger in FINGERS
        )
        self.pose = None
        self._last_pose_stamps = {}
        self.finger_pose_arrivals = dict.fromkeys(FINGERS)
        self.poses = deque(maxlen=3000)
        self.pose_drops = 0
        self.writer = None
        self.stream_timing = {}
        self.release_force_threshold_n = release_force_threshold_n
        self._force_release_events = deque(maxlen=4096)
        self._force_release_drops = 0
        self._force_release_state = None
        self._micro_gait_force_threshold_n = None
        self._finger_contact_lost = False
        self._force_release_last_arrival = None
        self.error = None
        self.demo_axis = "x"
        self.demo_neutral_deg = DEFAULT_NEUTRAL_DEG
        self.demo_motion_start = None
        self.demo_alignment = np.eye(3)
        self.demo_baseline = np.array([0.0, 0.0, 0.0, 1.0])
        self._force_bias_status = None
        self._force_bias_retired_processors = deque(maxlen=16)
        self._force_bias_arrival = None
        self._force_bias_service_ready = False
        self._force_bias_pending = False
        self._force_bias_queued = False
        self._force_bias_sent_at = None
        self._force_bias_baseline = None
        self._force_bias_expected = None
        self._force_bias_acknowledged = False
        self._force_bias_ack_status_seq = None
        self._force_bias_uncertain = False
        self._force_bias_error = None
        self._force_bias_future = None  # Accessed only by the ROS worker.
        self._finger_frame_services_ready = False
        self._finger_frame_pending = None
        self._finger_frame_queued = False
        self._finger_frame_baseline = None
        self._finger_frame_sent_at = None
        self._finger_frame_error = None
        self._finger_frame_future = None
        self._finger_frame_client = None
        self.thread = threading.Thread(target=self._run, daemon=True, name="study-ros")
        self.thread.start()

    def _track_timing_locked(self, name, stamp, receipt=None):
        """Track accepted rows only. Detaching the writer freezes this trial's summary."""
        entry = self.stream_timing[name]
        previous = entry["last_source_timestamp_sec"]
        if previous is None:
            entry["first_source_timestamp_sec"] = stamp
        else:
            entry["nonincreasing_count"] += int(stamp <= previous)
            entry["max_source_gap_sec"] = max(entry["max_source_gap_sec"], stamp - previous)
        entry["last_source_timestamp_sec"] = stamp
        entry["count"] += 1
        if receipt is not None:
            delay = receipt - stamp
            for field, extreme in (("min_receipt_minus_source_sec", min), ("max_receipt_minus_source_sec", max)):
                entry[field] = delay if previous is None else extreme(entry[field], delay)

    def sample_force(self, kind, finger, data, arrival=None):
        receipt = time.time() if kind == "raw" and not self.demo else None
        arrival = time.monotonic() if arrival is None else arrival
        key = kind, finger
        if key not in self.values:
            return
        required = 4 if kind == "force" else 7
        try:
            values = tuple(float(v) for v in data)
            if len(values) != required or not all(math.isfinite(v) for v in values):
                raise ValueError("Unexpected force message")
        except (ValueError, TypeError, OverflowError):
            with self.lock:
                self.invalid[key] += 1
            return
        with self.lock:
            old = self.times[key]
            if old and arrival - old > STALE_SEC:
                self.gaps[key] += 1
            self.values[key] = values
            self.times[key] = arrival
            self.rates[key].append(arrival)
            self.force_history.append(
                key, ForceHistorySample(arrival, values[-1], values[:-1])
            )
            if self.writer:
                if self.writer.add(kind, finger, (values[-1], *values[:-1])) and not self.demo:
                    self._track_timing_locked(f"{kind}_{finger}", values[-1], receipt)
                if kind == "force":
                    self._observe_force_release_locked(arrival)

    def _observe_force_release_locked(self, arrival):
        """Latch force transitions at receipt time, independent of GUI redraws."""
        if self.writer is None:
            return
        fingers = {finger: {"value": self.values["force", finger],
                            "arrival": self.times["force", finger]} for finger in FINGERS}
        event = grip_observation(
            fingers, arrival, max_age_sec=STALE_SEC,
            release_force_threshold_n=self.release_force_threshold_n,
            micro_gait_force_threshold_n=self._micro_gait_force_threshold_n)
        if event is None:
            return
        released = event["released"]
        contact_lost = "low_force" in event
        if released == self._force_release_state and contact_lost == self._finger_contact_lost:
            return
        self._force_release_state = released
        self._finger_contact_lost = contact_lost
        # A callback can capture its receipt time before waiting for begin()'s
        # lock. Keep transitions ordered without changing sample/CSV timestamps.
        event_arrival = (arrival if self._force_release_last_arrival is None else
                         max(arrival, self._force_release_last_arrival))
        self._force_release_last_arrival = event_arrival
        event["arrival"] = event_arrival
        # Three callbacks can share a receipt time. A simultaneous full release
        # supersedes the intermediate low force seen on the first finger.
        if (released and self._force_release_events
                and "low_force" in self._force_release_events[-1]
                and self._force_release_events[-1]["arrival"] == event_arrival):
            self._force_release_events.pop()
        if len(self._force_release_events) == self._force_release_events.maxlen:
            self._force_release_drops += 1
        self._force_release_events.append(event)

    def drain_force_release_events(self):
        """Detach recorded force transitions and cumulative queue losses."""
        with self.lock:
            events = list(self._force_release_events)
            self._force_release_events.clear()
            return {"events": events, "drops": self._force_release_drops}

    def drain_recording_updates(self):
        """Detach poses and grip transitions at one callback-lock boundary."""
        with self.lock:
            updates = {"poses": list(self.poses), "events": list(self._force_release_events),
                       "drops": self._force_release_drops}
            self.poses.clear()
            self._force_release_events.clear()
            return updates

    def drain_neutral_reset_updates(self):
        """Capture a fresh neutral and pending updates at one recording boundary."""
        with self.lock:
            captured_at = time.monotonic()
            if self.writer is None:
                raise ValueError("No recording is active for a neutral reset.")
            if self.pose is None or not 0 <= captured_at - self.pose.arrival <= STALE_SEC:
                raise ValueError("Fresh Sensor 4 tracking is required to reset neutral.")
            updates = {"pose": self.pose, "captured_at": captured_at,
                       "poses": list(self.poses), "events": list(self._force_release_events),
                       "drops": self._force_release_drops}
            self.poses.clear()
            self._force_release_events.clear()
            return updates

    def _receive_tf(self, message, now_sec):
        """Handle each direct Polhemus transform, including multiple updates in one message."""
        for transform in message.transforms:
            frame = transform.child_frame_id
            if transform.header.frame_id != "polhemus_base" or frame not in FINGER_BY_POSE_FRAME:
                continue
            finger = FINGER_BY_POSE_FRAME[frame]
            if self.sensor4_only and finger is not None:
                continue
            source = transform.header.stamp
            stamp = source.sec + source.nanosec * 1e-9
            if abs(now_sec - stamp) > STALE_SEC or stamp <= self._last_pose_stamps.get(finger, 0.0):
                continue
            rotation = transform.transform.rotation
            translation = transform.transform.translation
            if self.sample_pose((rotation.x, rotation.y, rotation.z, rotation.w), stamp,
                                position=(translation.x, translation.y, translation.z), finger=finger):
                self._last_pose_stamps[finger] = stamp

    def sample_pose(self, quaternion, source_timestamp, arrival=None, *, position=None, finger=None):
        arrival = time.monotonic() if arrival is None else arrival
        if finger not in POSE_FILES:
            return False
        try:
            quaternion = tuple(normalize_quaternion(quaternion))
            if position is not None:
                position = tuple(float(value) for value in position)
                if len(position) != 3 or not all(math.isfinite(value) for value in position):
                    return False
            if not math.isfinite(source_timestamp):
                return False
        except (ValueError, TypeError, OverflowError):
            return False
        with self.lock:
            # A later force snapshot cannot establish grip for an earlier queued pose.
            grip_confirmed = None
            if finger is None and self.writer and not self.sensor4_only:
                grip_confirmed = self._force_release_state is False and not self._finger_contact_lost and all(
                    0 <= arrival - self.times["force", name] <= STALE_SEC for name in FINGERS)
            sample = PoseSample(quaternion, float(source_timestamp), arrival,
                                (None, None, None) if position is None else position, grip_confirmed)
            if finger is None:
                self.pose = sample
                if len(self.poses) == self.poses.maxlen:
                    self.pose_drops += 1
                self.poses.append(sample)
            elif position is not None:
                self.finger_pose_arrivals[finger] = arrival
            if self.writer:
                accepted = self.writer.add("pose", finger, (sample.source_timestamp, *quaternion, *sample.position))
                stream = f"pose_{finger or 'sensor4'}"
                if accepted and stream in self.stream_timing:
                    self._track_timing_locked(stream, sample.source_timestamp)
        return True

    def snapshot(self):
        with self.lock:
            fingers = {}
            for finger in FINGERS:
                key = "force", finger
                arrivals = self.rates[key]
                rate = (len(arrivals) - 1) / (arrivals[-1] - arrivals[0]) if len(arrivals) > 1 and arrivals[-1] > arrivals[0] else 0.0
                fingers[finger] = {"value": self.values[key], "arrival": self.times[key], "rate": rate,
                                   "raw_arrival": self.times["raw", finger],
                                   "pose_arrival": self.finger_pose_arrivals[finger]}
            return {"fingers": fingers, "pose": self.pose, "pose_drops": self.pose_drops,
                    "force_release_events_supported": True,
                    "error": self.error, "force_bias": self._force_bias_snapshot_locked(time.monotonic()),
                    "finger_frame_bias": self._finger_frame_snapshot_locked(time.monotonic())}

    def force_history_snapshot(self, now=None):
        """Copy the rolling plot history separately from frequent status reads."""
        return self.force_history.snapshot(now)

    def _force_bias_snapshot_locked(self, now):
        status = self._force_bias_status
        fresh = (status is not None and self._force_bias_arrival is not None
                 and 0 <= now - self._force_bias_arrival <= FORCE_BIAS_STATUS_MAX_AGE)
        stopped = self.stop_event.is_set()
        available = bool(not self.demo and not stopped and fresh and self._force_bias_service_ready)
        busy = bool(status and status["busy"] and not self.demo and not stopped)
        pending = self._force_bias_pending and not stopped
        state = status["state"] if status else "unavailable"
        message = "Central force processing is unavailable. Start ATI_processing_node."
        if self.demo:
            state, message = "disabled", "Force bias is unavailable in demo mode."
        elif stopped:
            state, message = "disabled", "Force bias is unavailable after shutdown."
        elif pending:
            if self._force_bias_uncertain:
                state = "uncertain"
                message = ("Force-bias confirmation was lost; calibration may still be running. "
                           "Waiting for current processing status. If confirmation does not recover, "
                           "restart the central processor and GUI; acquisition nodes can stay running.")
            elif self._force_bias_queued:
                state, message = "requesting", "Force-bias request queued."
            elif not self._force_bias_acknowledged:
                state, message = "requesting", "Requesting force bias; keep all sensors unloaded and still."
            else:
                message = "Force bias is running; keep all sensors unloaded and still."
            if not fresh:
                message += " Processing status is missing; recording remains blocked."
        elif status and not available:
            state, message = "stale", "Force processing is disconnected or its status is stale."
        elif available:
            message = {"idle": "Ready to request force bias.",
                       "waiting": "Waiting for fresh readings from all three sensors.",
                       "warming": "Force-bias warmup; keep all sensors unloaded and still.",
                       "collecting": "Collecting force bias; keep all sensors unloaded and still.",
                       "ready": "Force bias completed; all three sensor offsets are active.",
                       "failed": "Force bias failed; check the error and retry."}[state]
        error = self._force_bias_error or (status["last_error"] if status and not pending else None)
        if error and not pending:
            message = error
        return {"available": available, "pending": bool(pending), "busy": busy, "state": state,
                "ready": bool(status and status["ready"] and available and not busy and not pending),
                "generation": status["generation"] if status else None,
                "processor_id": status["processor_id"] if status else None,
                "request_id": status["request_id"] if status else None,
                "status_seq": status["status_seq"] if status else None,
                "sample_counts": dict(status["sample_counts"]) if status else {},
                "biases": deepcopy(status["biases"]) if status else None,
                "bias_metadata": deepcopy(status["bias_metadata"]) if status else None,
                "finger_frames": deepcopy(status.get("finger_frames")) if status else None,
                "last_error": error, "message": message}

    def _finger_frame_snapshot_locked(self, now):
        status = self._force_bias_status
        fresh = (status is not None and self._force_bias_arrival is not None
                 and 0 <= now - self._force_bias_arrival <= FORCE_BIAS_STATUS_MAX_AGE)
        return {
            "available": bool(not self.demo and not self.stop_event.is_set() and fresh
                              and status.get("finger_frames") is not None
                              and self._finger_frame_services_ready),
            "pending": self._finger_frame_pending,
            "frames": deepcopy(status.get("finger_frames")) if status else None,
            "last_error": self._finger_frame_error,
        }

    def request_finger_frame_bias(self, finger):
        """Queue one platform-pose capture without calling ROS on Tk's thread."""
        with self.lock:
            status = self._finger_frame_snapshot_locked(time.monotonic())
            force_bias = self._force_bias_snapshot_locked(time.monotonic())
            if (finger not in SENSORS or not status["available"] or status["pending"]
                    or force_bias["pending"] or force_bias["busy"] or self.writer is not None):
                return False
            frame = status["frames"][str(SENSORS[finger])]
            self._finger_frame_baseline = (self._force_bias_status["processor_id"],
                                           frame["generation"] if frame else 0)
            self._finger_frame_pending, self._finger_frame_queued = finger, True
            self._finger_frame_error = self._finger_frame_sent_at = None
            return True

    def _resolve_finger_frame_bias_locked(self):
        if not self._finger_frame_pending:
            return
        processor, generation = self._finger_frame_baseline
        status = self._force_bias_status
        if status["processor_id"] != processor:
            self._finger_frame_pending = None
            self._finger_frame_queued = False
            self._finger_frame_error = "Force processor restarted; repeat finger frame bias."
            return
        frames = status.get("finger_frames")
        frame = frames.get(str(SENSORS[self._finger_frame_pending])) if frames else None
        if self._finger_frame_sent_at is not None and frame and frame["generation"] > generation:
            self.events.put(("info", f"{self._finger_frame_pending.title()} frame bias complete."))
            self._finger_frame_pending = None
            self._finger_frame_error = None

    def _cancel_finger_frame_future(self):
        future, client = self._finger_frame_future, self._finger_frame_client
        self._finger_frame_future = self._finger_frame_client = None
        if future is not None:
            client.remove_pending_request(future)
            future.cancel()

    def _poll_finger_frame_bias(self, clients, request_factory, now=None):
        now = time.monotonic() if now is None else now
        ready = all(client.service_is_ready() for client in clients.values())
        with self.lock:
            self._finger_frame_services_ready = ready
            finger, queued = self._finger_frame_pending, self._finger_frame_queued
            self._finger_frame_queued = False
            if queued:
                status = self._finger_frame_snapshot_locked(now)
                if (not status["available"] or self.writer is not None
                        or self._force_bias_snapshot_locked(now)["busy"]):
                    self._finger_frame_pending = None
                    self._finger_frame_error = "Finger frame bias was not sent; check the processor and retry."
                    queued = False
                else:
                    self._finger_frame_sent_at = now
        if finger is None or queued:
            self._cancel_finger_frame_future()
        if queued:
            client = clients[finger]
            try:
                self._finger_frame_future = client.call_async(request_factory())
                self._finger_frame_client = client
            except Exception as exc:
                with self.lock:
                    self._finger_frame_pending = None
                    self._finger_frame_error = f"Finger frame bias request failed: {exc}"
                return
        future = self._finger_frame_future
        if future is not None and future.done():
            self._finger_frame_future = self._finger_frame_client = None
            try:
                response = future.result()
                with self.lock:
                    if self._finger_frame_pending and not response.success:
                        self._finger_frame_pending = None
                        self._finger_frame_error = response.message or "Finger frame bias failed."
            except Exception as exc:
                with self.lock:
                    self._finger_frame_error = f"Finger frame response lost: {exc}. Waiting for processing status."
        with self.lock:
            if (self._finger_frame_pending and self._finger_frame_sent_at is not None
                    and now - self._finger_frame_sent_at > FORCE_BIAS_ACK_TIMEOUT):
                self._finger_frame_error = "Finger frame confirmation delayed; waiting for processing status."

    def request_force_bias(self):
        """Queue a tare without calling ROS from Tk's thread or blocking it."""
        with self.lock:
            status = self._force_bias_snapshot_locked(time.monotonic())
            if (not status["available"] or status["pending"] or status["busy"] or self._finger_frame_pending
                    or self.writer is not None):
                return False
            self._force_bias_pending = self._force_bias_queued = True
            self._force_bias_acknowledged = self._force_bias_uncertain = False
            self._force_bias_ack_status_seq = None
            self._force_bias_error = None
            self._force_bias_sent_at = self._force_bias_baseline = self._force_bias_expected = None
            return True

    @staticmethod
    def _parse_force_bias_status(data):
        status = json.loads(data)
        if not isinstance(status, dict):
            raise ValueError("Force-bias status must be an object")
        state = status.get("state")
        if state not in ("idle", "waiting", "warming", "collecting", "ready", "failed"):
            raise ValueError("Unknown force-bias state")
        if type(status.get("busy")) is not bool or type(status.get("ready")) is not bool:
            raise ValueError("Invalid force-bias flags")
        if status["busy"] != (state in ("waiting", "warming", "collecting")):
            raise ValueError("Inconsistent force-bias phase")
        if state == "ready" and not status["ready"]:
            raise ValueError("Completed bias is not ready")
        for field in ("generation", "request_id", "status_seq"):
            if type(status.get(field)) is not int or status[field] < 0:
                raise ValueError("Invalid force-bias transaction identifier")
        if not isinstance(status.get("processor_id"), str) or not status["processor_id"]:
            raise ValueError("Missing force-processing instance identifier")
        counts = status.get("sample_counts")
        if (not isinstance(counts, dict) or set(counts) != {"1", "2", "3"}
                or any(type(value) is not int or value < 0 for value in counts.values())):
            raise ValueError("Invalid force-bias sample counts")
        if status.get("last_error") is not None and not isinstance(status["last_error"], str):
            raise ValueError("Invalid force-bias error")
        return {**status, "sample_counts": dict(counts), "last_error": status.get("last_error"),
                "biases": _bias_vectors(status.get("biases")),
                "finger_frames": _finger_frame_records(status.get("finger_frames")),
                "bias_metadata": _bias_metadata(status.get("bias_metadata"))}

    def sample_force_bias_status(self, data, arrival=None):
        """Accept ordered, identified status heartbeats from the processing node."""
        arrival = time.monotonic() if arrival is None else arrival
        try:
            status = self._parse_force_bias_status(data)
        except (ValueError, TypeError, OverflowError):
            return False
        with self.lock:
            old = self._force_bias_status
            if status["processor_id"] in self._force_bias_retired_processors:
                return False
            if old and old["processor_id"] == status["processor_id"]:
                if (status["status_seq"] <= old["status_seq"]
                        or status["request_id"] < old["request_id"]
                        or status["generation"] < old["generation"]):
                    return False
            elif old:
                self._force_bias_retired_processors.append(old["processor_id"])
                if self._force_bias_pending:
                    self._force_bias_pending = self._force_bias_queued = False
                    self._force_bias_error = "Force processor restarted; request force bias again."
            self._force_bias_status = status
            self._force_bias_arrival = arrival
            self._resolve_force_bias_locked(arrival)
            self._resolve_finger_frame_bias_locked()
        return True

    def _resolve_force_bias_locked(self, now=None):
        now = time.monotonic() if now is None else now
        status, baseline = self._force_bias_status, self._force_bias_baseline
        if (not self._force_bias_pending or self._force_bias_sent_at is None
                or status is None or baseline is None
                or status["status_seq"] <= baseline["status_seq"]
                or self._force_bias_arrival is None
                or not 0 <= now - self._force_bias_arrival <= FORCE_BIAS_STATUS_MAX_AGE
                or not (self._force_bias_acknowledged or self._force_bias_uncertain)):
            return
        expected_processor, expected_request = self._force_bias_expected
        if status["processor_id"] != expected_processor:
            return
        if status["request_id"] > expected_request:
            self._force_bias_pending = False
            self._force_bias_error = "Another force-bias request superseded this request; check the current processing status."
            return
        if (status["request_id"] != expected_request
                or (self._force_bias_ack_status_seq is not None
                    and status["status_seq"] <= self._force_bias_ack_status_seq)):
            return
        if status["busy"]:
            return
        if status["state"] == "ready" and status["generation"] > baseline["generation"]:
            self._force_bias_pending = False
            self._force_bias_error = None
        elif status["state"] == "failed":
            self._force_bias_pending = False
            self._force_bias_error = status["last_error"] or "Force bias failed; check sensor input and retry."

    def _poll_force_bias(self, client, request_factory, now=None):
        """Run service readiness, dispatch and future polling on the ROS worker."""
        now = time.monotonic() if now is None else now
        ready = bool(client.service_is_ready())
        with self.lock:
            self._force_bias_service_ready = ready
            queued = self._force_bias_queued
            if queued:
                self._force_bias_queued = False
                current = self._force_bias_snapshot_locked(now)
                if not current["available"] or current["busy"] or self.stop_event.is_set():
                    self._force_bias_pending = False
                    self._force_bias_error = "Force-bias request was not sent; check the processing node and retry."
                    queued = False
                else:
                    self._force_bias_baseline = dict(self._force_bias_status)
                    self._force_bias_expected = (self._force_bias_status["processor_id"],
                                                 self._force_bias_status["request_id"] + 1)
                    self._force_bias_sent_at = now
        if queued:
            self._cancel_force_bias_future(client)
            try:
                self._force_bias_future = client.call_async(request_factory())
            except Exception as exc:
                with self.lock:
                    self._force_bias_pending = False
                    self._force_bias_error = f"Force-bias request failed: {exc}. Retry after checking ROS."
                return
        future = self._force_bias_future
        if future is None:
            return
        if future.done():
            self._force_bias_future = None
            try:
                response = future.result()
            except Exception as exc:
                with self.lock:
                    if self._force_bias_pending:
                        self._force_bias_uncertain = True
                        self._force_bias_error = f"Force-bias response lost: {exc}. Waiting for processing status."
                        self._resolve_force_bias_locked(now)
                return
            with self.lock:
                if not self._force_bias_pending:
                    return
                if not response.success:
                    self._force_bias_pending = False
                    self._force_bias_error = response.message or "Force-bias request rejected; check the processing node."
                else:
                    try:
                        acknowledgement = json.loads(response.message)
                        processor = acknowledgement["processor_id"]
                        request_id = acknowledgement["request_id"]
                        status_seq = acknowledgement["status_seq"]
                        if (not isinstance(processor, str) or not processor
                                or type(request_id) is not int or request_id < 1
                                or type(status_seq) is not int or status_seq < 1
                                or processor != self._force_bias_baseline["processor_id"]
                                or request_id <= self._force_bias_baseline["request_id"]
                                or status_seq <= self._force_bias_baseline["status_seq"]):
                            raise ValueError("Invalid force-bias acknowledgement")
                        self._force_bias_expected = processor, request_id
                        self._force_bias_ack_status_seq = status_seq
                    except (ValueError, TypeError, KeyError):
                        self._force_bias_uncertain = True
                        self._force_bias_error = "Force-bias response has no transaction ID; waiting for processing status."
                    else:
                        self._force_bias_acknowledged = True
                        self._force_bias_uncertain = False
                        self._force_bias_error = None
                    self._resolve_force_bias_locked(now)
        else:
            with self.lock:
                if (self._force_bias_pending and self._force_bias_sent_at is not None
                        and now - self._force_bias_sent_at >= FORCE_BIAS_ACK_TIMEOUT):
                    self._force_bias_uncertain = True
                    self._force_bias_error = "Force-bias response timed out; waiting for current processing status."
                    self._resolve_force_bias_locked(now)

    def _cancel_force_bias_future(self, client):
        """Release a local service future; this never stops the remote processor."""
        future, self._force_bias_future = self._force_bias_future, None
        if future is not None:
            try:
                future.cancel()
            finally:
                client.remove_pending_request(future)

    def drain_poses(self):
        with self.lock:
            result = list(self.poses)
            self.poses.clear()
            return result

    def counters(self):
        with self.lock:
            return {"invalid": {f"{k[0]}_{k[1]}": v for k, v in self.invalid.items()},
                    "gaps": {f"{k[0]}_{k[1]}": v for k, v in self.gaps.items()}, "pose_drops": self.pose_drops}

    def begin(self, writer, axis, *, neutral_deg=DEFAULT_NEUTRAL_DEG, alignment=None, baseline=None,
              expected_bias=None, micro_gait_force_threshold_n=None):
        """Begin recording, with demo poses expressed using the real trial frames.

        alignment maps object/mesh axes to sensor4 axes; baseline is the sensor4 xyzw
        quaternion captured at trial start. Omitted frames retain the original
        identity-frame demo behavior. expected_bias binds a live writer to the
        offsets captured in its startup files, checked under the callback lock.
        A per-finger threshold enables contact checks for this recording only.
        """
        neutral_deg = float(neutral_deg)
        if not math.isfinite(neutral_deg) or neutral_deg < 0:
            raise ValueError("Neutral band must be a finite nonnegative angle.")
        axis = axis or "z"
        if axis not in ("x", "y", "z"):
            raise ValueError("Demo axis must be x, y, or z.")
        alignment = np.eye(3) if alignment is None else np.array(alignment, dtype=float, copy=True)
        if (alignment.shape != (3, 3) or not np.all(np.isfinite(alignment))
                or not np.allclose(alignment.T @ alignment, np.eye(3), atol=1e-6, rtol=0)
                or not math.isclose(float(np.linalg.det(alignment)), 1.0, abs_tol=1e-6)):
            raise ValueError("Demo alignment must be a proper 3 by 3 rotation matrix.")
        baseline = normalize_quaternion([0, 0, 0, 1] if baseline is None else baseline)
        with self.lock:
            bias_status = self._force_bias_snapshot_locked(time.monotonic())
            if self._finger_frame_pending:
                raise ValueError("Wait for finger frame bias confirmation before starting a recording.")
            if bias_status["pending"] or bias_status["busy"]:
                raise ValueError("Wait for force bias to finish before starting a recording.")
            if expected_bias is not None and not self.demo:
                current = force_bias_record(bias_status)
                if (not isinstance(expected_bias, dict)
                        or any(current[field] != expected_bias.get(field)
                               for field in ("processor_id", "generation", "request_id", "biases", "finger_frames"))):
                    raise ValueError("Force bias or finger frame calibration changed before recording started; retry to capture the current offsets.")
            self.poses.clear()
            if not self.demo or self.sensor4_only:
                names = ["pose_sensor4"]
                if not self.sensor4_only:
                    names.extend(f"{kind}_{finger}" for kind, finger in self.values)
                    names.extend(f"pose_{finger}" for finger in FINGERS)
                self.stream_timing = {
                    name: {"count": 0, "first_source_timestamp_sec": None, "last_source_timestamp_sec": None,
                           "max_source_gap_sec": 0.0, "nonincreasing_count": 0}
                    for name in names
                }
                if not self.sensor4_only:
                    for finger in FINGERS:
                        self.stream_timing[f"raw_{finger}"].update(
                            min_receipt_minus_source_sec=None, max_receipt_minus_source_sec=None)
                # The GUI enqueues the neutral Sensor 4 row before attaching the bridge.
                stamp = getattr(writer, "metadata", {}).get("baseline_source_timestamp_sec")
                if isinstance(stamp, (float, int)):
                    self._track_timing_locked("pose_sensor4", stamp)
            self.writer = writer
            self._force_release_events.clear()
            self._force_release_drops = 0
            self._force_release_state = None
            self._micro_gait_force_threshold_n = micro_gait_force_threshold_n
            self._finger_contact_lost = False
            self._force_release_last_arrival = None
            self._observe_force_release_locked(time.monotonic())
            self.demo_axis = axis
            self.demo_neutral_deg = neutral_deg
            self.demo_alignment = alignment
            self.demo_baseline = baseline
            self.demo_motion_start = time.monotonic() if self.demo else None

    def end(self):
        with self.lock:
            writer = self.writer
            self.writer = None
            self.demo_motion_start = None
            return writer

    def end_with_poses(self):
        """Detach the writer and return its remaining pose history atomically.

        A separate end()/drain_poses() pair can include a pose arriving after the
        recording boundary. The owner consumes these final recorded poses before
        closing the progress CSV and computing the trial summary. Pending force
        transitions remain frozen for drain_force_release_events(); callbacks
        after writer detachment cannot add events beyond this same boundary.
        """
        with self.lock:
            writer = self.writer
            self.writer = None
            self.demo_motion_start = None
            poses = list(self.poses)
            self.poses.clear()
            return writer, poses

    def _run_demo(self):
        while not self.stop_event.is_set():
            now, stamp = time.monotonic(), time.time()
            for index, finger in enumerate(FINGERS):
                values = (2.0 * math.sin(now * 1.3 + index), 1.5 * math.cos(now + index),
                          5.0 + 2.0 * math.sin(now * .6 + index), 35.0 * math.sin(now + index),
                          18.0 * math.cos(now * .8 + index), 28.0 * math.sin(now * .5 + index), stamp)
                self.sample_force("force", finger, (*values[:3], stamp), now)
                self.sample_force("raw", finger, values, now)
                self.sample_pose((0., 0., 0., 1.), stamp, now,
                                 position=(.03 * (index - 1), .03, .1), finger=finger)
            with self.lock:
                start, axis = self.demo_motion_start, self.demo_axis
                amplitude = self.demo_neutral_deg + 10.0
                alignment, baseline = self.demo_alignment, self.demo_baseline
            q = np.array([0.0, 0.0, 0.0, 1.0])
            if start is not None:
                phase = (now - start) % 6.0
                angle = float(np.interp(phase, [0, .4, 1.4, 1.8, 2.8, 3.2, 4.2, 4.6, 5.6, 6.0],
                                        [0, 0, amplitude, amplitude, 0, 0, -amplitude, -amplitude, 0, 0]))
                # Rt = R0 @ A @ Rtask @ A.T. A rotates the task axis into
                # sensor coordinates, then q0 * qrelative applies the baseline.
                half_angle = math.radians(angle) / 2
                vector = alignment[:, "xyz".index(axis)] * math.sin(half_angle)
                scalar = math.cos(half_angle)
                q[:3] = (baseline[3] * vector + scalar * baseline[:3]
                         + np.cross(baseline[:3], vector))
                q[3] = baseline[3] * scalar - np.dot(baseline[:3], vector)
            self.sample_pose(q, stamp, now, position=(0., 0., .1))
            self.stop_event.wait(1.0 / self.pose_rate)

    def _run(self):
        if self.demo and not self.sensor4_only:
            self._run_demo()
            return
        context = node = executor = bias_client = None
        frame_clients = {}
        external_shutdown = ()
        try:
            import rclpy
            from rclpy.context import Context
            from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
            from rclpy.node import Node
            from rclpy.signals import SignalHandlerOptions
            from tf2_msgs.msg import TFMessage
            external_shutdown = (ExternalShutdownException,)
            context = Context()
            # The main GUI owns SIGINT/SIGTERM so it can save the active trial
            # before tearing down Tk and ROS. Do not install ROS signal handlers.
            rclpy.init(context=context, signal_handler_options=SignalHandlerOptions.NO)
            node = Node("erie_user_study", context=context)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            subscriptions = []
            if not self.sensor4_only:
                from std_msgs.msg import Float64MultiArray, String
                from std_srvs.srv import Trigger

                for kind, topics in (("raw", RAW_TOPICS), ("force", FORCE_TOPICS)):
                    for finger, topic in topics.items():
                        def receive(message, kind=kind, finger=finger):
                            self.sample_force(kind, finger, message.data)
                        subscriptions.append(node.create_subscription(Float64MultiArray, topic, receive, 1000))
                subscriptions.append(node.create_subscription(
                    String, FORCE_BIAS_STATUS_TOPIC,
                    lambda message: self.sample_force_bias_status(message.data), 10))
                bias_client = node.create_client(Trigger, FORCE_BIAS_SERVICE)
                frame_clients = {finger: node.create_client(Trigger, service)
                                 for finger, service in FINGER_FRAME_BIAS_SERVICES.items()}

            def receive_tf(message):
                self._receive_tf(message, node.get_clock().now().nanoseconds * 1e-9)

            subscriptions.append(node.create_subscription(TFMessage, "/tf", receive_tf, 1000))
            self.events.put(("info", "Sensor 4 test: waiting for live sensor4 TF; ATI is disabled."
                             if self.sensor4_only else
                             "ROS connected. Waiting for all four sensor poses and finger-frame force streams."))
            while not self.stop_event.is_set() and context.ok():
                executor.spin_once(timeout_sec=.05)
                if bias_client is not None:
                    self._poll_force_bias(bias_client, Trigger.Request)
                    self._poll_finger_frame_bias(frame_clients, Trigger.Request)
        except external_shutdown:
            # Context shutdown is a normal way for the executor to stop.
            pass
        except Exception as exc:
            self.error = repr(exc)
            self.events.put(("error", "ROS connection failed: " + self.error))
        finally:
            with self.lock:
                self._force_bias_service_ready = False
                self._force_bias_pending = self._force_bias_queued = False
                self._finger_frame_services_ready = False
                self._finger_frame_pending = None
                self._finger_frame_queued = False
            # Attempt every cleanup even if a preceding resource reports an
            # error. In particular, a node failure must not strand its context.
            for name, resource, close in (
                ("finger-frame request", self, lambda value: value._cancel_finger_frame_future()),
                ("force-bias request", bias_client, self._cancel_force_bias_future),
                ("executor", executor, lambda value: value.shutdown()),
                ("node", node, lambda value: value.destroy_node()),
                ("context", context, lambda value: value.try_shutdown()),
            ):
                if resource is None:
                    continue
                try:
                    close(resource)
                except Exception as exc:
                    self.error = self.error or repr(exc)
                    self.events.put(("error", f"ROS {name} cleanup failed: {exc!r}"))

    def stop(self):
        """Stop acquisition and return after the worker releases its resources."""
        self.stop_event.set()
        self.thread.join()
