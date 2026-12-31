"""Read active Polhemus pose recordings and build an offline notebook player."""

from html import escape
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from data_process.utils.study_data import analysis_directory, read_trial_metadata
from utils.diagnostics.study_recording import read_stream
from utils.gui.study_io import FINGER_BY_POSE_FRAME, POSE_FILES, POSE_HEADER, active_trial_metadata
from utils.gui.study_model import load_trials
from utils.paths import PROJECT_ROOT, STUDY_DATA_DIR


PROTOCOL = PROJECT_ROOT / "docs/user_study_docs/Trials_lookup.csv"
DISPLAY_HZ = 30
GAP_SEC = 0.05  # Same threshold as the offline recording audit.


def _display_samples(raw):
    """Keep measured poses at about 30 Hz, plus endpoints on both sides of gaps."""
    t = raw[:, 0] - raw[0, 0]
    before_gap = np.flatnonzero(np.diff(t) > GAP_SEC)
    first_in_bin = np.flatnonzero(np.diff(np.floor(t * DISPLAY_HZ))) + 1
    keep = np.unique(np.r_[0, first_in_bin, before_gap, before_gap + 1, len(t) - 1])
    xyz = raw[keep, 5:8] * 1000
    quaternions = Rotation.from_quat(raw[keep, 1:5]).as_quat()
    center = (xyz.max(axis=0) + xyz.min(axis=0)) / 2
    return {
        "time": t[keep].round(6).tolist(),
        "position": xyz.round(4).tolist(),
        "quaternion": quaternions.round(6).tolist(),
        "breaks": np.searchsorted(keep, before_gap).tolist(),
        "center": center.tolist(),
        "radius": float(np.linalg.norm(xyz - center, axis=1).max()),
    }


def load_pose_trials(user, task, sensor, diameter_mm=(50, 80), include_practice=False):
    """Load numbered trials by diameter, with optional practice last in each group."""
    participant = analysis_directory(STUDY_DATA_DIR, user)
    frame = f"sensor{sensor}"
    if frame not in FINGER_BY_POSE_FRAME:
        raise ValueError("Choose sensor 1 (thumb), 2 (middle), 3 (index) or 4 (object).")
    finger = FINGER_BY_POSE_FRAME[frame]
    diameters = (diameter_mm,) if isinstance(diameter_mm, int) else tuple(diameter_mm)
    specs = [s for s in load_trials(PROTOCOL)
             if s.diameter_mm in diameters and task.strip().lower() in (s.task_name.lower(), s.task)
             and (include_practice or not s.practice)]
    if not specs:
        raise ValueError("Choose Roll, Pitch, Yaw or Gait and diameter 50, 80 or (50, 80).")

    active = dict(active_trial_metadata(participant, specs))
    trials, skipped = [], []
    for spec in sorted(specs, key=lambda s: (s.diameter_mm, s.practice, s.repetition)):
        label = "Practice" if spec.practice else f"Trial {spec.repetition}"
        try:
            if spec not in active:
                raise ValueError("No active recording")
            path = active[spec]
            meta = read_trial_metadata(path, spec)
            if meta.get("demo") or not meta.get("data_recorded") or meta.get("write_error"):
                raise ValueError("No usable live recording")
            schema = meta["pose_schema"]
            if (schema["reference_frame"] != "polhemus_base" or schema["quaternion_order"] != "xyzw"
                    or schema["units"]["position"] != "m"):
                raise ValueError("Unexpected pose frame, quaternion order or position unit")
            count = meta["pose_recorded_counts"][finger or "sensor4"]
            if count < 2:
                raise ValueError(f"Only {count} pose samples")
            raw = read_stream(path.parent / "polhemus_sensors_poses" / POSE_FILES[finger],
                              POSE_HEADER, count)
            trials.append({"diameter": spec.diameter_mm, "label": label, **_display_samples(raw)})
        except (OSError, KeyError, TypeError, ValueError) as exc:
            skipped.append(f"{spec.diameter_mm} mm {label} — {exc}")

    if not trials:
        raise ValueError(f"No playable {frame} recordings for {participant.name}, {task}. "
                         + skipped[0])
    return {
        "user": participant.name, "task": specs[0].task_name,
        "sensor": f"Sensor {sensor} · {(finger or 'object').title()}",
        "trials": trials, "skipped": skipped,
    }


def pose_player(recordings):
    """Embed one isolated player with no network or kernel callbacks."""
    from IPython.display import IFrame

    template = Path(__file__).with_suffix(".html").read_text(encoding="utf-8")
    payload = json.dumps(recordings, separators=(",", ":"), allow_nan=False).replace("<", r"\u003c")
    source = template.replace("/*RECORDINGS*/", payload)
    height = 780 if len(recordings["trials"]) > 10 else 620
    return IFrame("about:blank", width="100%", height=height,
                  extras=['title="Polhemus pose viewer"', 'sandbox="allow-scripts"',
                          f'srcdoc="{escape(source)}"'])
