"""Study lookup, orientation measurements, and cycle counting without GUI or hardware."""

from __future__ import annotations

import csv
from dataclasses import dataclass
import math
from numbers import Real
import operator
from pathlib import Path
import re

import numpy as np


PROTOCOL_TASKS = {"Roll": "roll", "Pitch": "pitch", "Yaw": "yaw", "Gait": "finger_gating"}
_TASK_CODES = {"roll": "R", "pitch": "P", "yaw": "Y", "finger_gating": "G"}
_AXES = {"roll": "x", "pitch": "y", "yaw": "z", "finger_gating": "z"}
DEFAULT_NEUTRAL_DEG = 5.0


@dataclass(frozen=True)
class TrialSpec:
    reference: str
    code: str
    diameter_mm: int
    task: str
    repetition: int | None
    practice: bool

    @property
    def status(self) -> str:
        return "Practice" if self.practice else "Formal"

    @property
    def task_name(self) -> str:
        return next(name for name, task in PROTOCOL_TASKS.items() if task == self.task)

    @property
    def lookup_fields(self) -> dict:
        return {"Trial_Reference_Number": self.reference, "Status": self.status,
                "Diameter": self.diameter_mm, "Task": self.task_name,
                "Trial_Number": "NA" if self.practice else self.repetition}

    @property
    def axis(self) -> str:
        """Object-local task axis, moving with the object."""
        return _AXES[self.task]

    @property
    def task_position(self) -> int | None:
        return None if self.repetition is None else self.repetition + 1

    @property
    def display_number(self) -> str:
        """Keep the lookup reference, including its leading zero or practice prefix."""
        return self.reference


def load_trials(path: str | Path) -> list[TrialSpec]:
    """Read trial definitions; participant sets determine their execution order."""
    trials = []
    references = set()
    codes = set()
    with Path(path).open(newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream, skipinitialspace=True)
        if reader.fieldnames is None:
            raise ValueError("Trial lookup is empty.")
        reader.fieldnames = [name.strip() for name in reader.fieldnames]
        required = {"Trial_Reference_Number", "Status", "Diameter", "Task", "Trial_Number"}
        if not required.issubset(reader.fieldnames):
            raise ValueError("Trial lookup needs columns: " + ", ".join(sorted(required)) + ".")
        for row_number, row in enumerate(reader, start=2):
            reference = (row.get("Trial_Reference_Number") or "").strip()
            status = (row.get("Status") or "").strip()
            diameter = (row.get("Diameter") or "").strip()
            task_name = (row.get("Task") or "").strip()
            number = (row.get("Trial_Number") or "").strip()
            if status not in ("Practice", "Formal"):
                raise ValueError(f"Status must be Practice or Formal on row {row_number}.")
            if not diameter.isascii() or not diameter.isdecimal() or int(diameter) <= 0:
                raise ValueError(f"Invalid diameter on row {row_number}: {diameter!r}")
            if task_name not in PROTOCOL_TASKS:
                raise ValueError(f"Invalid task on row {row_number}: {task_name!r}")
            practice = status == "Practice"
            if (practice and number != "NA") or (not practice and
                    (not number.isascii() or not number.isdecimal())):
                raise ValueError(f"Trial_Number must be NA for Practice or a nonnegative integer for Formal on row {row_number}.")
            repetition = None if practice else int(number)
            task = PROTOCOL_TASKS[task_name]
            suffix = "Practice" if practice else str(repetition)
            code = f"{int(diameter)}{_TASK_CODES[task]}{suffix}"
            reference_pattern = r"P\d+" if practice else r"\d+"
            if re.fullmatch(reference_pattern, reference) is None:
                raise ValueError(f"Invalid trial reference on row {row_number}: {reference!r}")
            if reference in references or code in codes:
                raise ValueError(f"Duplicate trial on row {row_number}: {reference!r}, {code!r}")
            references.add(reference)
            codes.add(code)
            trials.append(TrialSpec(reference, code, int(diameter), task,
                                    repetition, practice))
    if not trials:
        raise ValueError("Trial lookup contains no trials.")
    return trials


def trials_for_user(trials: list[TrialSpec], user: str, assignments: dict,
                    task_sets: dict) -> list[TrialSpec]:
    """Resolve references in assigned-set, object-block, and task-list order."""
    if not isinstance(assignments, dict) or not assignments:
        raise ValueError("User assignments must be a nonempty JSON object.")
    if not isinstance(task_sets, dict) or not task_sets:
        raise ValueError("Task sets must be a nonempty JSON object.")
    if user not in assignments:
        raise ValueError(f"No trial set is assigned to user ID {user!r}.")
    sets = assignments[user]
    if (not isinstance(sets, list) or not sets
            or any(not isinstance(name, str) for name in sets)):
        raise ValueError(f"User {user!r} needs a nonempty list of set names.")
    lookup = {trial.reference: trial for trial in trials}
    ordered = []
    seen = set()
    for name in sets:
        blocks = task_sets.get(name)
        if not isinstance(blocks, dict) or not blocks:
            raise ValueError(f"Missing or empty task set: {name!r}.")
        for diameter, block in blocks.items():
            if not isinstance(block, dict) or not isinstance(block.get("tasks"), list) or not block["tasks"]:
                raise ValueError(f"Set {name!r}, diameter {diameter!r} needs a nonempty tasks list.")
            for reference in block["tasks"]:
                if not isinstance(reference, str) or reference not in lookup:
                    raise ValueError(f"Unknown trial reference in set {name!r}: {reference!r}.")
                if reference in seen:
                    raise ValueError(f"Duplicate trial reference for user {user!r}: {reference!r}.")
                trial = lookup[reference]
                if str(trial.diameter_mm) != diameter:
                    raise ValueError(f"Trial {reference!r} does not match diameter {diameter!r} in set {name!r}.")
                ordered.append(trial)
                seen.add(reference)
    return ordered


def normalize_quaternion(quaternion) -> np.ndarray:
    """Return a finite unit quaternion in ROS order (x, y, z, w)."""
    value = np.asarray(quaternion, dtype=float)
    if value.shape != (4,) or not np.all(np.isfinite(value)):
        raise ValueError("Quaternion must contain four finite values in xyzw order.")
    scale = np.max(np.abs(value))
    if scale == 0:
        raise ValueError("A zero quaternion has no orientation.")
    scaled = value / scale
    return scaled / np.linalg.norm(scaled)


def quaternion_to_matrix(quaternion) -> np.ndarray:
    """Convert an xyzw quaternion to a proper 3 by 3 rotation matrix."""
    x, y, z, w = normalize_quaternion(quaternion)
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


def _rotation_matrix(value) -> np.ndarray:
    matrix = np.asarray(value, dtype=float)
    if (matrix.shape != (3, 3) or not np.all(np.isfinite(matrix))
            or not np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-6, rtol=0)
            or not math.isclose(float(np.linalg.det(matrix)), 1.0, abs_tol=1e-6)):
        raise ValueError("Expected a finite, proper 3 by 3 rotation matrix.")
    return matrix


def relative_rotation(baseline_quat, current_quat, alignment_matrix=None) -> np.ndarray:
    """Measure baseline-relative rotation in the aligned coordinate frame.

    A maps that frame's coordinates to sensor 4 coordinates, so the result is
    A.T @ R0.T @ Rt @ A. The study GUI passes the configured sensor4-from-object rotation to measure
    rotation in baseline object axes; omitted alignment retains sensor axes.
    """
    alignment = np.eye(3) if alignment_matrix is None else _rotation_matrix(alignment_matrix)
    baseline = quaternion_to_matrix(baseline_quat)
    current = quaternion_to_matrix(current_quat)
    return alignment.T @ baseline.T @ current @ alignment


def _matrix_to_quaternion(matrix: np.ndarray) -> np.ndarray:
    """Stable xyzw conversion, including rotations close to 180 degrees."""
    trace = float(np.trace(matrix))
    if trace > 0:
        scale = math.sqrt(trace + 1) * 2
        return np.array([(matrix[2, 1] - matrix[1, 2]) / scale,
                         (matrix[0, 2] - matrix[2, 0]) / scale,
                         (matrix[1, 0] - matrix[0, 1]) / scale, scale / 4])
    i = int(np.argmax(np.diag(matrix)))
    j, k = (i + 1) % 3, (i + 2) % 3
    scale = math.sqrt(max(0, 1 + matrix[i, i] - matrix[j, j] - matrix[k, k])) * 2
    quaternion = np.zeros(4)
    quaternion[i] = scale / 4
    quaternion[j] = (matrix[j, i] + matrix[i, j]) / scale
    quaternion[k] = (matrix[k, i] + matrix[i, k]) / scale
    quaternion[3] = (matrix[k, j] - matrix[j, k]) / scale
    return quaternion


def signed_angle_degrees(rotation_matrix, axis: str | np.ndarray) -> float:
    """Return signed twist about a fixed axis in [-180, 180) degrees.

    Swing/twist projection excludes rotation about other axes. A 180-degree
    swing perpendicular to the requested axis has no defined twist and raises
    ValueError; it must not be treated as a valid tracking sample.
    """
    if isinstance(axis, str):
        if axis not in ("x", "y", "z"):
            raise ValueError("Rotation axis must be x, y, or z.")
        direction = np.eye(3)[("x", "y", "z").index(axis)]
    else:
        direction = np.asarray(axis, dtype=float)
        if direction.shape != (3,) or not np.all(np.isfinite(direction)):
            raise ValueError("Rotation axis must be a finite three-component vector.")
        scale = np.max(np.abs(direction))
        if scale == 0:
            raise ValueError("Rotation axis must be nonzero.")
        direction = direction / scale
        direction = direction / np.linalg.norm(direction)
    quaternion = _matrix_to_quaternion(_rotation_matrix(rotation_matrix))
    projected = float(np.dot(quaternion[:3], direction))
    scalar = float(quaternion[3])
    if math.hypot(projected, scalar) < 1e-10:
        raise ValueError("Twist is undefined for this perpendicular 180-degree swing.")
    angle = math.degrees(2 * math.atan2(projected, scalar))
    return (angle + 180) % 360 - 180


@dataclass(frozen=True)
class RotationAxisSample:
    """An adjacent-sample rotation measured in the previous object's axes."""

    step_rotation_deg: float | None
    step_angle_deg: float | None
    accumulated_angle_deg: float
    axis: tuple[float, float, float] | None
    error_deg: float | None
    continuous: bool
    status: str


class RotationAxisTracker:
    """Track moving-object axis error and signed incremental task rotation.

    Inputs are the GUI's calibrated baseline-object rotation matrices C.
    C_previous.T @ C_current expresses each step in the previous object's
    coordinates, so its task axis moves with the object. The signed twist
    about that axis is summed for every valid step. minimum_rotation_deg
    only hides unreliable axis directions during small movements; its 0.05
    degree default matches the RViz guide, not a calibrated noise floor.

    A missing or invalid interval cannot be integrated. The retained sum
    then covers only observed intervals and continuous stays False until
    reset(), even after valid tracking resumes.
    """

    def __init__(self, axis: str, minimum_rotation_deg: float = .05,
                 max_gap_sec: float = .5):
        if axis not in ("x", "y", "z"):
            raise ValueError("Rotation axis must be x, y, or z.")
        self.axis = axis
        self.minimum_rotation_deg = float(minimum_rotation_deg)
        self.max_gap_sec = float(max_gap_sec)
        if (not math.isfinite(self.minimum_rotation_deg)
                or not 0 <= self.minimum_rotation_deg <= 180
                or not math.isfinite(self.max_gap_sec) or self.max_gap_sec <= 0):
            raise ValueError("Invalid rotation-axis threshold or sample gap.")
        self._axis_index = ("x", "y", "z").index(axis)
        self.reset()

    def _unavailable(self, status: str) -> RotationAxisSample:
        self.sample = RotationAxisSample(None, None, self._accumulated_angle_deg,
                                         None, None, self._continuous, status)
        return self.sample

    def reset(self):
        """Start a new measurement, clearing accumulated angle and interruptions."""
        self._previous_rotation = None
        self._last_timestamp = None
        self._accumulated_angle_deg = 0.0
        self._continuous = True
        self._unavailable("waiting")

    def break_tracking(self):
        """Discard the adjacent reference, retaining an explicitly incomplete sum."""
        self._previous_rotation = None
        self._last_timestamp = None
        self._continuous = False
        self._unavailable("unavailable")

    def rebase_at_current_pose(self):
        """Express the last measured pose in its own frame, preserving the trial integral."""
        if self._previous_rotation is not None:
            self._previous_rotation = np.eye(3)

    def _invalid(self) -> RotationAxisSample:
        self.break_tracking()
        return self._unavailable("invalid")

    def update(self, rotation, timestamp) -> RotationAxisSample | None:
        """Return a measurement, or None when a duplicate source time is ignored."""
        try:
            time = float(timestamp)
            if not math.isfinite(time):
                return self._invalid()
            if self._last_timestamp is not None:
                if time == self._last_timestamp:
                    return None
                if time < self._last_timestamp:
                    return self._invalid()
            current = _rotation_matrix(rotation)
        except (ValueError, TypeError, OverflowError):
            return self._invalid()

        if self._previous_rotation is None:
            self._previous_rotation = current.copy()
            self._last_timestamp = time
            return self._unavailable("waiting")
        if time - self._last_timestamp > self.max_gap_sec:
            self._previous_rotation = current.copy()
            self._last_timestamp = time
            self._continuous = False
            return self._unavailable("tracking_gap")

        increment = self._previous_rotation.T @ current
        try:
            step_angle = signed_angle_degrees(increment, self.axis)
            quaternion = normalize_quaternion(_matrix_to_quaternion(increment))
        except (ValueError, TypeError, OverflowError):
            return self._invalid()
        if quaternion[3] < 0:
            quaternion = -quaternion
        vector_norm = float(np.linalg.norm(quaternion[:3]))
        step_rotation = math.degrees(2 * math.atan2(vector_norm, float(quaternion[3])))
        self._previous_rotation = current.copy()
        self._last_timestamp = time
        self._accumulated_angle_deg += step_angle
        if step_rotation < self.minimum_rotation_deg or vector_norm < 1e-12:
            axis, error, status = None, None, "low_motion"
        else:
            direction = quaternion[:3] / vector_norm
            axis = tuple(float(component) for component in direction)
            component = min(1.0, max(0.0, abs(float(direction[self._axis_index]))))
            error = math.degrees(math.acos(component))
            status = "valid"
        self.sample = RotationAxisSample(step_rotation, step_angle, self._accumulated_angle_deg,
                                         axis, error, self._continuous, status)
        return self.sample


class RotationCounter:
    """Count neutral -> either side -> neutral -> opposite side -> neutral.

    Angles may be unwrapped sums of moving-object task-axis increments.
    Positive and negative lie strictly outside the neutral band.
    Reaching or passing through a zone is enough; no hold is required.
    Adjacent fresh samples also register zones crossed between them, in their
    traversal order. Invalid samples, backwards timestamps, or gaps greater
    than max_gap_sec discard the partial sequence and crossing reference while
    preserving completed cycles. Repeated timestamps contribute nothing.
    A completed sequence counts only when its fraction of available axial-error
    samples above the angle threshold does not exceed the configured ratio.
    Loss of finger contact can end an armed attempt before the final neutral.
    All attempts, including failures, retain their pose source-time boundaries.
    """

    _OPPOSITE = {"positive": "negative", "negative": "positive"}
    _INSTRUCTIONS = {
        "seek_neutral": "Pass through neutral.",
        "either_direction": "Rotate beyond the neutral band in either direction.",
        "positive": "Rotate in the positive direction beyond the neutral band.",
        "neutral_after_positive": "Pass through neutral.",
        "negative": "Rotate in the negative direction beyond the neutral band.",
        "neutral_after_negative": "Pass through neutral.",
        "complete": "All cycles complete.",
    }

    def __init__(self, neutral_deg: float = DEFAULT_NEUTRAL_DEG,
                 target_cycles: int = 20, max_gap_sec: float = .5, *,
                 axial_error_threshold_deg: float = 30.0,
                 axial_error_max_exceedance_ratio: float = .20):
        self.neutral_deg = float(neutral_deg)
        self.max_gap_sec = float(max_gap_sec)
        self.target_cycles = operator.index(target_cycles)
        if (not all(math.isfinite(value) for value in
                    (self.neutral_deg, self.max_gap_sec))
                or self.neutral_deg < 0
                or self.max_gap_sec <= 0
                or self.target_cycles <= 0):
            raise ValueError("Invalid rotation counter thresholds, timing, or cycle count.")
        self.axial_error_threshold_deg = self._quality_threshold(
            axial_error_threshold_deg, "Axial-error angle threshold", 90.0)
        self.axial_error_max_exceedance_ratio = self._quality_threshold(
            axial_error_max_exceedance_ratio, "Axial-error exceedance ratio", 1.0)
        self.count = 0
        self.cycle_results = []
        self.phase = "seek_neutral"
        self._last_angle = None
        self._last_timestamp = None
        self._clear_attempt()

    @staticmethod
    def _quality_threshold(value, name: str, maximum: float) -> float:
        if isinstance(value, bool) or not isinstance(value, Real):
            raise ValueError(f"{name} must be a finite number from 0 to {maximum:g}.")
        try:
            value = float(value)
        except (ValueError, OverflowError) as exc:
            raise ValueError(f"{name} must be a finite number from 0 to {maximum:g}.") from exc
        if not math.isfinite(value) or not 0 <= value <= maximum:
            raise ValueError(f"{name} must be a finite number from 0 to {maximum:g}.")
        return value

    @property
    def attempted_cycles(self) -> int:
        return len(self.cycle_results)

    @property
    def failed_cycles(self) -> list[dict]:
        return [cycle for cycle in self.cycle_results if cycle["failed"]]

    @property
    def complete(self) -> bool:
        return self.count >= self.target_cycles

    @property
    def _returning_to_finish(self) -> bool:
        return (self.first_direction is not None
                and self.phase == f"neutral_after_{self._OPPOSITE[self.first_direction]}")

    @property
    def instruction(self) -> str:
        if self._returning_to_finish:
            return "Return to neutral to finish the cycle."
        return self._INSTRUCTIONS[self.phase]

    @property
    def progress(self) -> float:
        return min(1.0, self.count / self.target_cycles)

    def _restart_partial(self):
        self.phase = "complete" if self.complete else "seek_neutral"
        self._last_angle = None
        self._clear_attempt()

    def _clear_attempt(self):
        self.first_direction = None
        self._cycle_start_timestamp = None
        self._cycle_start_elapsed = None
        self._cycle_valid_samples = 0
        self._cycle_exceeding_samples = 0

    def _begin_cycle(self, timestamp: float, elapsed_sec: float | None):
        self._clear_attempt()
        self.phase = "either_direction"
        self._cycle_start_timestamp = timestamp
        self._cycle_start_elapsed = elapsed_sec

    @staticmethod
    def _optional_finite(value) -> float | None:
        if value is None or isinstance(value, bool):
            return None
        try:
            value = float(value)
        except (TypeError, ValueError, OverflowError):
            return None
        return value if math.isfinite(value) else None

    def _add_axial_error(self, error_deg):
        error = self._optional_finite(error_deg)
        if error is not None:
            self._cycle_valid_samples += 1
            self._cycle_exceeding_samples += int(error > self.axial_error_threshold_deg)

    def _finish_cycle(self, timestamp: float, elapsed_sec: float | None, *,
                      low_force: dict | None = None) -> bool:
        ratio = (self._cycle_exceeding_samples / self._cycle_valid_samples
                 if self._cycle_valid_samples else None)
        reason = None
        if low_force is not None:
            reason = "micro_finger_gaiting"
        elif ratio is not None and ratio > self.axial_error_max_exceedance_ratio:
            reason = "axial_error"
        failed = reason is not None
        if not failed:
            self.count += 1
        self.cycle_results.append({
            "attempt_number": self.attempted_cycles + 1,
            "first_direction": self.first_direction,
            "successful_cycle_number": None if failed else self.count,
            "failed": failed,
            "failure_reason": reason,
            **({"low_force": low_force} if low_force is not None else {}),
            "start_source_timestamp_sec": self._cycle_start_timestamp,
            "end_source_timestamp_sec": timestamp,
            "start_elapsed_sec": self._cycle_start_elapsed,
            "end_elapsed_sec": elapsed_sec,
            "valid_samples": self._cycle_valid_samples,
            "exceeding_samples": self._cycle_exceeding_samples,
            "exceedance_ratio": ratio,
        })
        if low_force is not None:
            self.reset_partial()
        elif self.complete:
            self.phase = "complete"
            self._clear_attempt()
        else:
            # The neutral boundary starts the next attempt, but this pose's
            # error sample belongs only to the attempt that just ended.
            self._begin_cycle(timestamp, elapsed_sec)
        return not failed

    def fail_micro_gait(self, low_force: dict, elapsed_sec: float):
        """End the armed cycle at its last pose, retaining the separate force timestamp."""
        if self._cycle_start_timestamp is not None:
            self._finish_cycle(self._last_timestamp, elapsed_sec, low_force=low_force)

    def reset_partial(self):
        """Require a new neutral visit, retaining already completed cycles."""
        self._restart_partial()
        self._last_timestamp = None

    def _visited_zones(self, start: float, end: float) -> list[str]:
        """Return zones met along one continuous segment, in traversal order.

        Include an endpoint in a zone, even for a stationary sample. Each zone
        occurs at most once on a monotonic segment, so visiting a direction
        before the required neutral cannot satisfy a later transition.
        """
        low, high = min(start, end), max(start, end)
        zones = []
        if low < -self.neutral_deg:
            zones.append("negative")
        if low <= self.neutral_deg and high >= -self.neutral_deg:
            zones.append("neutral")
        if high > self.neutral_deg:
            zones.append("positive")
        return zones if end >= start else zones[::-1]

    def update(self, angle_deg: float, timestamp: float, *,
               axial_error_deg: float | None = None,
               elapsed_sec: float | None = None) -> bool:
        """Return True only when a fresh sample completes a successful cycle.

        Missing axial errors are excluded from the fraction. An attempt without
        available errors retains a null ratio and passes this threshold rule.
        """
        if self.complete:
            return False
        try:
            angle, time = float(angle_deg), float(timestamp)
        except (TypeError, ValueError, OverflowError):
            self._restart_partial()
            return False
        if not math.isfinite(angle) or not math.isfinite(time):
            self._restart_partial()
            return False
        if self._last_timestamp is not None:
            if time < self._last_timestamp:
                self._restart_partial()
                return False
            if time == self._last_timestamp:
                return False
            if time - self._last_timestamp > self.max_gap_sec:
                self._restart_partial()
        self._last_timestamp = time
        start = angle if self._last_angle is None else self._last_angle
        self._last_angle = angle
        elapsed = self._optional_finite(elapsed_sec)
        if self._cycle_start_timestamp is not None:
            self._add_axial_error(axial_error_deg)
        completed = False
        for zone in self._visited_zones(start, angle):
            if zone == "neutral":
                if self.phase == "seek_neutral":
                    self._begin_cycle(time, elapsed)
                    self._add_axial_error(axial_error_deg)
                elif self._returning_to_finish:
                    completed = self._finish_cycle(time, elapsed)
                    if self.complete:
                        break
                elif self.phase in ("neutral_after_positive", "neutral_after_negative"):
                    self.phase = self._OPPOSITE[self.first_direction]
            elif self.phase == "either_direction" or self.phase == zone:
                if self.first_direction is None:
                    self.first_direction = zone
                self.phase = f"neutral_after_{zone}"
        return completed
