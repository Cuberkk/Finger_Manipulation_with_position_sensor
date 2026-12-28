"""Resolve study recordings for offline analysis."""

from dataclasses import asdict
import json
from pathlib import Path
import re

from utils.gui.study_io import participant_directory, validate_user


_PILOT = re.compile(r"Pilot([0-9]+)", re.IGNORECASE)


def analysis_directory(root, user):
    """Keep pilot recordings separate from the GUI's numbered user folders."""
    pilot = _PILOT.fullmatch(validate_user(user))
    if pilot:
        return Path(root) / f"Pilot{int(pilot[1]):02d}"
    return participant_directory(root, user)


def read_trial_metadata(path, spec):
    """Check the active trial against its protocol entry and participant folder."""
    meta = json.loads(path.read_text(encoding="utf-8"))
    folder = path.parents[3].name
    allowed = [folder]
    # Pilots recorded as UserNN can retain that name after the folder is renamed.
    pilot = _PILOT.fullmatch(folder)
    if pilot:
        allowed.append(f"User{pilot[1]}")
    if meta.get("trial") != asdict(spec) or meta.get("participant_directory") not in allowed:
        raise ValueError(f"Trial metadata does not match the selection in {path}")
    return meta
