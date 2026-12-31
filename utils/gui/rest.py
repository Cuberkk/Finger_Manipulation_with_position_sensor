"""Study settings and monotonic countdowns, independent of Tk and ROS."""
from __future__ import annotations

import ast
from dataclasses import dataclass, field
import math
import operator
from pathlib import Path
from typing import NamedTuple

import numpy as np

from utils.gui.study_model import DEFAULT_NEUTRAL_DEG, PROTOCOL_TASKS, TrialSpec


_REQUIRED_KINDS = ("formal_trial_rest", "practice_trial_rest", "objects")
_KINDS = _REQUIRED_KINDS + ("formal_block_rest",)
_LEGACY_REST_NAMES = {"trials": "formal_trial_rest", "tasks": "practice_trial_rest"}
_STUDY_SETTINGS = ("SENSOR4_FROM_OBJECT",)
_NEUTRAL_SETTINGS = {task: f"NEUTRAL_DEG_{name.upper()}" for name, task in PROTOCOL_TASKS.items()}
_OPTIONAL_SETTINGS = ("TF_WAIT_TOLERANCE_MS", "FORCE_LIMIT_N", "TORQUE_LIMIT_NMM",
                      "NIDAQ_SAMPLE_RATE_HZ", "LABJACK_SAMPLE_RATE_HZ", "POSE_RATE_HZ",
                      "RELEASE_FORCE_THRESHOLD_N", "MICRO_GAIT_FORCE_THRESHOLD_N",
                      "PICKUP_SEC", "REGRASP_SEC", "HOLD_NEUTRAL_SEC", "NEUTRAL_DEG",
                      *_NEUTRAL_SETTINGS.values(),
                      "AXIAL_ERROR_THRESHOLD_DEG", "AXIAL_ERROR_MAX_EXCEEDANCE_RATIO",
                      "DEMO_SENSOR4_ONLY", "formal_target_cycles", "training_target_cycles",
                      "DISPLAY_INITIAL_ROTATION", "FINGER_FRAME_BIAS_BASE_FROM_FINGER",
                      "OBJECT_FROM_SENSOR4", "formal_block_size")
_SETTING_NAMES = _KINDS + _STUDY_SETTINGS + _OPTIONAL_SETTINGS
DEFAULT_TF_WAIT_TOLERANCE_MS = 500.0
DEFAULT_FORCE_LIMIT_N = 10.0
DEFAULT_TORQUE_LIMIT_NMM = 100.0
DEFAULT_NIDAQ_SAMPLE_RATE_HZ = 350.0
DEFAULT_LABJACK_SAMPLE_RATE_HZ = 350.0
DEFAULT_POSE_RATE_HZ = 200.0
DEFAULT_RELEASE_FORCE_THRESHOLD_N = 0.5
DEFAULT_MICRO_GAIT_FORCE_THRESHOLD_N = 0.10
DEFAULT_PICKUP_SEC = 10
DEFAULT_REGRASP_SEC = 5
DEFAULT_HOLD_NEUTRAL_SEC = 5
DEFAULT_AXIAL_ERROR_THRESHOLD_DEG = 30.0
DEFAULT_AXIAL_ERROR_MAX_EXCEEDANCE_RATIO = 0.20
DEFAULT_TARGET_CYCLES = 20
DEFAULT_FORMAL_BLOCK_SIZE = 20
DEFAULT_FINGER_FRAME_BIAS_BASE_FROM_FINGER = ((0., -1., 0.), (1., 0., 0.), (0., 0., 1.))


def _whole_seconds(value, name):
    if isinstance(value, bool):
        raise ValueError(f"{name} must be a nonnegative whole number of seconds.")
    try:
        seconds = operator.index(value)
    except TypeError as exc:
        raise ValueError(f"{name} must be a nonnegative whole number of seconds.") from exc
    if seconds < 0:
        raise ValueError(f"{name} must be a nonnegative whole number of seconds.")
    return seconds


@dataclass(frozen=True)
class RestSpec:
    kind: str
    total_sec: int

    def __post_init__(self):
        if self.kind not in _KINDS:
            raise ValueError("Unknown rest kind. Expected one of " + ", ".join(_KINDS) + ".")
        _whole_seconds(self.total_sec, "Rest duration")


@dataclass(frozen=True)
class RestTimes:
    formal_trial_rest_sec: int
    practice_trial_rest_sec: int
    objects_sec: int
    formal_block_rest_sec: int | None = None
    formal_block_size: int = DEFAULT_FORMAL_BLOCK_SIZE

    def __post_init__(self):
        for kind in _REQUIRED_KINDS:
            _whole_seconds(getattr(self, f"{kind}_sec"), kind)
        if self.formal_block_rest_sec is not None:
            _whole_seconds(self.formal_block_rest_sec, "formal_block_rest")
        _positive_integer_setting(self.formal_block_size, "formal_block_size")

    def between(self, previous: TrialSpec, next: TrialSpec, *, formal_number: int = 0) -> RestSpec:
        """Select one rest using the completed trial's 1-based formal position."""
        if previous.diameter_mm != next.diameter_mm:
            return RestSpec("objects", self.objects_sec)
        if previous.practice:
            return RestSpec("practice_trial_rest", self.practice_trial_rest_sec)
        if (self.formal_block_rest_sec is not None and formal_number > 0
                and formal_number % self.formal_block_size == 0):
            return RestSpec("formal_block_rest", self.formal_block_rest_sec)
        return RestSpec("formal_trial_rest", self.formal_trial_rest_sec)


@dataclass(frozen=True)
class StudySettings:
    rest_times: RestTimes
    sensor4_from_object: np.ndarray
    tf_wait_tolerance_ms: float = DEFAULT_TF_WAIT_TOLERANCE_MS
    force_limit_n: float = DEFAULT_FORCE_LIMIT_N
    torque_limit_nmm: float = DEFAULT_TORQUE_LIMIT_NMM
    nidaq_sample_rate_hz: float = DEFAULT_NIDAQ_SAMPLE_RATE_HZ
    labjack_sample_rate_hz: float = DEFAULT_LABJACK_SAMPLE_RATE_HZ
    release_force_threshold_n: float = DEFAULT_RELEASE_FORCE_THRESHOLD_N
    pickup_sec: int = DEFAULT_PICKUP_SEC
    hold_neutral_sec: int = DEFAULT_HOLD_NEUTRAL_SEC
    axial_error_threshold_deg: float = DEFAULT_AXIAL_ERROR_THRESHOLD_DEG
    axial_error_max_exceedance_ratio: float = DEFAULT_AXIAL_ERROR_MAX_EXCEEDANCE_RATIO
    demo_sensor4_only: bool = False
    formal_target_cycles: int = DEFAULT_TARGET_CYCLES
    training_target_cycles: int = DEFAULT_TARGET_CYCLES
    display_initial_rotation: np.ndarray = field(default_factory=lambda: np.eye(3))
    finger_frame_bias_base_from_finger: np.ndarray = field(
        default_factory=lambda: np.array(DEFAULT_FINGER_FRAME_BIAS_BASE_FROM_FINGER))
    pose_rate_hz: float = DEFAULT_POSE_RATE_HZ
    object_from_sensor4: np.ndarray | None = None  # Homogeneous transform with translation in mm.
    regrasp_sec: int = DEFAULT_REGRASP_SEC
    micro_gait_force_threshold_n: float = DEFAULT_MICRO_GAIT_FORCE_THRESHOLD_N
    neutral_deg: float = DEFAULT_NEUTRAL_DEG
    neutral_deg_by_task: dict[str, float] = field(default_factory=dict)

    def neutral_deg_for(self, task: str) -> float:
        """Resolve the band by task, including independent Yaw and Gait values."""
        return self.neutral_deg_by_task.get(task, self.neutral_deg)


_ARITHMETIC = {ast.Add: operator.add, ast.Sub: operator.sub,
               ast.Mult: operator.mul, ast.Div: operator.truediv}
_NUMPY_FUNCTIONS = {"sin": np.sin, "cos": np.cos, "radians": np.radians,
                    "deg2rad": np.deg2rad, "sqrt": np.sqrt}


def _setting_value(node, values, numpy_enabled):
    """Resolve scalar expressions and matrix entries without executing file code."""
    def number(operand):
        value = _setting_value(operand, values, numpy_enabled)
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError("Expected a finite number.")
        return value

    if isinstance(node, ast.Constant):
        return node.value
    if isinstance(node, (ast.List, ast.Tuple)):
        return [_setting_value(item, values, numpy_enabled) for item in node.elts]
    if isinstance(node, ast.Name):
        if node.id not in values:
            raise ValueError(f"Unknown name {node.id}. Define it before use.")
        return values[node.id]
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, (ast.UAdd, ast.USub)):
        value = number(node.operand)
        return -value if isinstance(node.op, ast.USub) else value
    if isinstance(node, ast.BinOp) and type(node.op) in _ARITHMETIC:
        return _ARITHMETIC[type(node.op)](number(node.left), number(node.right))
    if (numpy_enabled and isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
            and isinstance(node.func.value, ast.Name) and node.func.value.id == "np"
            and node.func.attr in _NUMPY_FUNCTIONS and len(node.args) == 1 and not node.keywords):
        with np.errstate(invalid="raise", over="raise"):
            return float(_NUMPY_FUNCTIONS[node.func.attr](float(number(node.args[0]))))
    raise ValueError("Unsupported configuration expression.")


def _read_settings(path: str | Path) -> dict:
    """Read settings and allow numeric helpers referenced by later assignments."""
    path = Path(path)
    try:
        module = ast.parse(path.read_text(encoding="utf-8-sig"), filename=str(path))
    except SyntaxError as exc:
        raise ValueError(f"Invalid study configuration: {exc.msg}") from exc
    values = {}
    unused_helpers = set()
    numpy_enabled = False
    for statement in module.body:
        if (isinstance(statement, ast.Import) and len(statement.names) == 1
                and statement.names[0].name == "numpy" and statement.names[0].asname == "np"):
            numpy_enabled = True
            continue
        if (isinstance(statement, ast.Expr) and isinstance(statement.value, ast.Constant)
                and isinstance(statement.value.value, str)):
            continue
        if (isinstance(statement, ast.Assign) and len(statement.targets) == 1
                and isinstance(statement.targets[0], ast.Name)):
            name, expression = statement.targets[0].id, statement.value
        elif isinstance(statement, ast.AnnAssign) and isinstance(statement.target, ast.Name):
            name, expression = statement.target.id, statement.value
        else:
            raise ValueError(f"Line {statement.lineno}: only assignments and 'import numpy as np' "
                             "are allowed in study settings.")
        if name in values or name == "np":
            raise ValueError(f"Unexpected or duplicate study setting: {name}.")
        try:
            value = _setting_value(expression, values, numpy_enabled)
        except (ArithmeticError, ValueError) as exc:
            raise ValueError(f"Line {statement.lineno}, {name}: {exc}") from exc
        unused_helpers.difference_update(node.id for node in ast.walk(expression)
                                         if isinstance(node, ast.Name))
        if name not in _SETTING_NAMES and name not in _LEGACY_REST_NAMES:
            if type(value) not in (int, float):
                raise ValueError(f"Unexpected study setting: {name}.")
            unused_helpers.add(name)
        values[name] = value
    # Catch misspelled settings even though helper names are user-defined.
    if unused_helpers:
        raise ValueError("Unexpected study setting: " + ", ".join(sorted(unused_helpers)) + ".")
    return {name: value for name, value in values.items()
            if name in _SETTING_NAMES or name in _LEGACY_REST_NAMES}


def _rest_times_from_values(values: dict) -> RestTimes:
    # Map older configuration files to the same completed-trial rule.
    if values.keys() & _LEGACY_REST_NAMES.keys():
        if values.keys() & _LEGACY_REST_NAMES.values():
            raise ValueError("Do not mix trials/tasks with formal_trial_rest/practice_trial_rest.")
        values = {_LEGACY_REST_NAMES.get(key, key): value for key, value in values.items()}
    missing = set(_REQUIRED_KINDS) - values.keys()
    if missing:
        raise ValueError("Missing rest time settings: " + ", ".join(sorted(missing)) + ".")
    seconds_by_kind = {}
    for name in _KINDS:
        if name not in values:
            continue
        seconds = values[name]
        if isinstance(seconds, bool) or not isinstance(seconds, (int, float)):
            raise ValueError(f"{name} must be a finite, nonnegative number of seconds.")
        try:
            valid = math.isfinite(seconds) and seconds >= 0
        except OverflowError:
            valid = False
        if not valid:
            raise ValueError(f"{name} must be a finite, nonnegative number of seconds.")
        seconds_by_kind[f"{name}_sec"] = math.ceil(seconds)
    return RestTimes(**seconds_by_kind,
                     formal_block_size=values.get("formal_block_size", DEFAULT_FORMAL_BLOCK_SIZE))


def load_rest_times(path: str | Path) -> RestTimes:
    """Read second settings without executing the configuration file.

    Rest-only files remain supported. Positive fractional seconds round up so
    the integer-second rest never shortens the requested duration.
    """
    return _rest_times_from_values(_read_settings(path))


def _transform_setting(value, name: str, *, homogeneous: bool = False) -> np.ndarray:
    """Validate a rotation or a homogeneous rigid transform without changing its units."""
    size = 4 if homogeneous else 3
    if (not isinstance(value, (list, tuple)) or len(value) != size
            or any(not isinstance(row, (list, tuple)) or len(row) != size for row in value)):
        kind = "4 by 4 homogeneous transform" if homogeneous else "3 by 3 rotation matrix"
        raise ValueError(f"{name} must be a {kind}.")
    if any(isinstance(entry, bool) or not isinstance(entry, (int, float))
           for row in value for entry in row):
        raise ValueError(f"{name} must contain only finite real numbers.")
    try:
        matrix = np.array(value, dtype=float)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f"{name} must contain only finite real numbers.") from exc
    if not np.all(np.isfinite(matrix)):
        raise ValueError(f"{name} must contain only finite real numbers.")
    if homogeneous and not np.array_equal(matrix[3], [0, 0, 0, 1]):
        raise ValueError(f"{name} must have last row [0, 0, 0, 1].")
    rotation = matrix[:3, :3]
    with np.errstate(over="ignore", invalid="ignore"):
        orthogonal = np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6, rtol=0)
    if not orthogonal or not math.isclose(float(np.linalg.det(rotation)), 1.0, abs_tol=1e-6):
        raise ValueError(f"The rotation in {name} must be orthogonal with determinant +1.")
    matrix.setflags(write=False)
    return matrix


def _tf_wait_tolerance_ms(value) -> float:
    name = "TF_WAIT_TOLERANCE_MS"
    message = f"{name} must be a finite, positive number of milliseconds."
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(message)
    try:
        milliseconds = float(value)
    except (ValueError, OverflowError) as exc:
        raise ValueError(message) from exc
    if not math.isfinite(milliseconds) or milliseconds <= 0:
        raise ValueError(message)
    return milliseconds


def _positive_setting(value, name: str) -> float:
    message = f"{name} must be a finite, positive number."
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(message)
    try:
        limit = float(value)
    except (ValueError, OverflowError) as exc:
        raise ValueError(message) from exc
    if not math.isfinite(limit) or limit <= 0:
        raise ValueError(message)
    return limit


def _positive_integer_setting(value, name: str) -> int:
    if type(value) is not int or value <= 0:
        raise ValueError(f"{name} must be a positive integer.")
    return value


def _bounded_setting(value, name: str, maximum: float = math.inf) -> float:
    message = (f"{name} must be a finite number between 0 and {maximum:g}, inclusive."
               if math.isfinite(maximum) else f"{name} must be a finite, nonnegative number.")
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(message)
    try:
        number = float(value)
    except (ValueError, OverflowError) as exc:
        raise ValueError(message) from exc
    if not math.isfinite(number) or not 0 <= number <= maximum:
        raise ValueError(message)
    return number


def load_study_settings(path: str | Path) -> StudySettings:
    """Load study, acquisition, timing, quality and display settings.

    Files with rest and mounting settings retain optional defaults.
    The configuration file is parsed without executing Python code.
    """
    values = _read_settings(path)
    if type(values.get("DEMO_SENSOR4_ONLY", False)) is not bool:
        raise ValueError("DEMO_SENSOR4_ONLY must be True or False.")
    missing = set(_STUDY_SETTINGS) - values.keys()
    if missing:
        raise ValueError("Missing study settings: " + ", ".join(sorted(missing)) + ".")
    sensor4_from_object = _transform_setting(values["SENSOR4_FROM_OBJECT"], "SENSOR4_FROM_OBJECT")
    object_from_sensor4 = None
    if "OBJECT_FROM_SENSOR4" in values:
        object_from_sensor4 = _transform_setting(
            values["OBJECT_FROM_SENSOR4"], "OBJECT_FROM_SENSOR4", homogeneous=True)
        if not np.allclose(object_from_sensor4[:3, :3], sensor4_from_object.T, atol=1e-6, rtol=0):
            raise ValueError("The rotation in OBJECT_FROM_SENSOR4 must equal the transpose of "
                             "SENSOR4_FROM_OBJECT.")
    return StudySettings(
        rest_times=_rest_times_from_values(values),
        sensor4_from_object=sensor4_from_object,
        object_from_sensor4=object_from_sensor4,
        display_initial_rotation=_transform_setting(
            values.get("DISPLAY_INITIAL_ROTATION", np.eye(3).tolist()), "DISPLAY_INITIAL_ROTATION"),
        finger_frame_bias_base_from_finger=_transform_setting(
            values.get("FINGER_FRAME_BIAS_BASE_FROM_FINGER", DEFAULT_FINGER_FRAME_BIAS_BASE_FROM_FINGER),
            "FINGER_FRAME_BIAS_BASE_FROM_FINGER"),
        tf_wait_tolerance_ms=_tf_wait_tolerance_ms(
            values.get("TF_WAIT_TOLERANCE_MS", DEFAULT_TF_WAIT_TOLERANCE_MS)),
        force_limit_n=_positive_setting(
            values.get("FORCE_LIMIT_N", DEFAULT_FORCE_LIMIT_N), "FORCE_LIMIT_N"),
        torque_limit_nmm=_positive_setting(
            values.get("TORQUE_LIMIT_NMM", DEFAULT_TORQUE_LIMIT_NMM), "TORQUE_LIMIT_NMM"),
        nidaq_sample_rate_hz=_positive_setting(
            values.get("NIDAQ_SAMPLE_RATE_HZ", DEFAULT_NIDAQ_SAMPLE_RATE_HZ), "NIDAQ_SAMPLE_RATE_HZ"),
        labjack_sample_rate_hz=_positive_setting(
            values.get("LABJACK_SAMPLE_RATE_HZ", DEFAULT_LABJACK_SAMPLE_RATE_HZ), "LABJACK_SAMPLE_RATE_HZ"),
        pose_rate_hz=_positive_setting(
            values.get("POSE_RATE_HZ", DEFAULT_POSE_RATE_HZ), "POSE_RATE_HZ"),
        release_force_threshold_n=_positive_setting(
            values.get("RELEASE_FORCE_THRESHOLD_N", DEFAULT_RELEASE_FORCE_THRESHOLD_N),
            "RELEASE_FORCE_THRESHOLD_N"),
        micro_gait_force_threshold_n=_positive_setting(
            values.get("MICRO_GAIT_FORCE_THRESHOLD_N", DEFAULT_MICRO_GAIT_FORCE_THRESHOLD_N),
            "MICRO_GAIT_FORCE_THRESHOLD_N"),
        pickup_sec=math.ceil(_positive_setting(
            values.get("PICKUP_SEC", DEFAULT_PICKUP_SEC), "PICKUP_SEC")),
        regrasp_sec=math.ceil(_positive_setting(
            values.get("REGRASP_SEC", DEFAULT_REGRASP_SEC), "REGRASP_SEC")),
        hold_neutral_sec=math.ceil(_positive_setting(
            values.get("HOLD_NEUTRAL_SEC", DEFAULT_HOLD_NEUTRAL_SEC), "HOLD_NEUTRAL_SEC")),
        neutral_deg=_bounded_setting(values.get("NEUTRAL_DEG", DEFAULT_NEUTRAL_DEG), "NEUTRAL_DEG"),
        neutral_deg_by_task={task: _bounded_setting(values[name], name)
                             for task, name in _NEUTRAL_SETTINGS.items() if name in values},
        axial_error_threshold_deg=_bounded_setting(
            values.get("AXIAL_ERROR_THRESHOLD_DEG", DEFAULT_AXIAL_ERROR_THRESHOLD_DEG),
            "AXIAL_ERROR_THRESHOLD_DEG", 90),
        axial_error_max_exceedance_ratio=_bounded_setting(
            values.get("AXIAL_ERROR_MAX_EXCEEDANCE_RATIO", DEFAULT_AXIAL_ERROR_MAX_EXCEEDANCE_RATIO),
            "AXIAL_ERROR_MAX_EXCEEDANCE_RATIO", 1),
        demo_sensor4_only=values.get("DEMO_SENSOR4_ONLY", False),
        formal_target_cycles=_positive_integer_setting(
            values.get("formal_target_cycles", DEFAULT_TARGET_CYCLES), "formal_target_cycles"),
        training_target_cycles=_positive_integer_setting(
            values.get("training_target_cycles", DEFAULT_TARGET_CYCLES), "training_target_cycles"),
    )


class RestSnapshot(NamedTuple):
    elapsed: int
    remaining: int
    progress: float
    complete: bool


@dataclass(frozen=True)
class RestCountdown:
    spec: RestSpec
    started: float

    def __post_init__(self):
        if not math.isfinite(self.started):
            raise ValueError("Rest start time must be finite.")

    @property
    def deadline(self):
        return self.started + self.spec.total_sec

    def snapshot(self, now: float) -> RestSnapshot:
        if not math.isfinite(now):
            raise ValueError("Rest time must be finite.")
        total = self.spec.total_sec
        if total == 0 or now >= self.deadline:
            return RestSnapshot(total, 0, 1.0, True)
        elapsed = min(total, max(0.0, now - self.started))
        return RestSnapshot(math.floor(elapsed), math.ceil(total - elapsed), elapsed / total, False)
