"""Participant progress derived from active live study recordings."""

from dataclasses import asdict
import json
from pathlib import Path
from tempfile import NamedTemporaryFile

from utils.gui.study_io import active_trial_metadata, participant_directory
from utils.gui.study_model import TrialSpec


class StudyProgress:
    """Use trial metadata as the source of truth across sessions and rerecordings."""

    def __init__(self, root: Path, user: str, assigned_sets: list[str], trials: list[TrialSpec]):
        self.path = participant_directory(root, user) / "study_progress.json"
        self.user = user
        self.assigned_sets = list(assigned_sets)
        self.trials = trials
        self.completed_at: dict[str, str] = {}
        for trial, path in active_trial_metadata(self.path.parent, trials):
            try:
                metadata = json.loads(path.read_text(encoding="utf-8"))
            except (FileNotFoundError, UnicodeError, json.JSONDecodeError):
                # An interrupted write cannot establish completion.
                continue
            self.update(trial, metadata)

    def update(self, trial: TrialSpec, metadata: dict | None = None):
        """A new or archived attempt invalidates the old completion immediately."""
        self.completed_at.pop(trial.reference, None)
        if not isinstance(metadata, dict):
            return
        target = metadata.get("target_cycles")
        count = metadata.get("completed_cycles")
        if (metadata.get("user_id", metadata.get("user_number")) == self.user
                and metadata.get("trial") == asdict(trial)
                and not metadata.get("demo") and metadata.get("data_recorded", True)
                and metadata.get("recording_kind", "trial") == "trial"
                and metadata.get("result") == "completed" and not metadata.get("write_error")
                and type(target) is int and type(count) is int and count >= target > 0):
            finished = metadata.get("finished_utc")
            self.completed_at[trial.reference] = finished if isinstance(finished, str) else ""

    @property
    def next_index(self) -> int | None:
        return next((i for i, trial in enumerate(self.trials)
                     if trial.reference not in self.completed_at), None)

    def summary(self) -> dict:
        done = [t for t in self.trials if t.reference in self.completed_at]
        practice = sum(t.practice for t in done)
        index = self.next_index
        upcoming = self.trials[index] if index is not None else None
        return {
            "user_id": self.user,
            "assigned_sets": self.assigned_sets,
            "total_trials": len(self.trials),
            "completed_trials": len(done),
            "completed_practice": practice,
            "completed_formal": len(done) - practice,
            "completed_references": [t.reference for t in done],
            "last_completed_reference": max(self.completed_at, key=self.completed_at.get, default=None),
            "next_trial_reference": upcoming.reference if upcoming else None,
            "next_trial_code": upcoming.code if upcoming else None,
            "study_completed": upcoming is None,
        }

    def save(self):
        """Replace the summary atomically without creating a new participant folder."""
        if not self.path.parent.is_dir():
            return
        content = json.dumps(self.summary(), indent=2) + "\n"
        if self.path.is_file() and self.path.read_bytes() == content.encode("utf-8"):
            return
        stream = NamedTemporaryFile(mode="w", encoding="utf-8", dir=self.path.parent,
                                    prefix=".study_progress_", delete=False)
        temporary = Path(stream.name)
        try:
            with stream:
                stream.write(content)
            temporary.replace(self.path)
        finally:
            temporary.unlink(missing_ok=True)
