"""Identify stationary cycle starts on the recorded Sensor 4 clock."""

import csv

import numpy as np
from scipy.ndimage import median_filter

from data_process.utils.study_data import cycle_source_interval


WINDOW_SEC = 0.080
MOTION_DEG = 1.5
MIN_HOLD_SEC = 0.120


def read_accumulated_angle(path):
    """Keep signed increments during low motion and mark tracking breaks explicitly."""
    if not path.is_file():
        return np.empty((0, 2))
    with path.open(encoding="utf-8-sig", newline="") as stream:
        samples = []
        for row in csv.DictReader(stream):
            value = row["accumulated_angle_deg"]
            valid = row["status"] in ("valid", "low_motion") and value
            samples.append((float(row["source_timestamp_sec"]), float(value) if valid else np.nan))
    return np.asarray(samples, dtype=float).reshape(-1, 2)


def _motion_onset(samples, start, max_gap, neutral_deg):
    """Find the first moving window, using only the uninterrupted cycle prefix."""
    t, angle = samples.T
    # Tracking recovery can arm a new cycle before the first usable increment.
    if len(t) and t[0] == start and not np.isfinite(angle[0]):
        t, angle = t[1:], angle[1:]
    if not len(t) or t[0] - start > WINDOW_SEC:
        return None
    breaks = np.flatnonzero(~np.isfinite(angle) | (np.diff(t, prepend=start) > max_gap))
    if breaks.size:
        t, angle = t[:breaks[0]], angle[:breaks[0]]
    if len(t) < 3 or t[-1] - start < MIN_HOLD_SEC + WINDOW_SEC / 2:
        return None

    # Suppress isolated spikes for detection only. Local differences also work
    # when the trial's accumulated angle stays nonzero after a new neutral.
    angle = median_filter(angle, size=3, mode="nearest")
    left = t[t + WINDOW_SEC <= t[-1]]
    right = left + WINDOW_SEC
    # Do not infer onset inside a sampling gap longer than the detection window.
    bracket = np.searchsorted(t, right)
    observed = t[bracket] - t[bracket - 1] <= WINDOW_SEC
    change = np.interp(right, t, angle) - angle[:len(left)]
    moving = np.flatnonzero(observed & (np.abs(change) >= MOTION_DEG))
    if not moving.size:
        return None
    onset = left[moving[0]] + WINDOW_SEC / 2
    # An immediate crossing or an earlier slow excursion is not an initial hold.
    if onset - start < MIN_HOLD_SEC or np.ptp(angle[t < onset]) > neutral_deg:
        return None
    return float(onset)


def trim_cycle_holds(table, angle_path, meta):
    """Remove leading holds from all synchronized columns, preserving source time."""
    cycles = meta.get("cycle_results", [])
    if not cycles:
        return table, []
    samples = read_accumulated_angle(angle_path)
    times = samples[:, 0]
    if not np.isfinite(times).all() or not (np.diff(times) > 0).all():
        raise ValueError(f"Expected increasing, finite angle timestamps in {angle_path}")

    stamps = table[:, 0]
    keep = np.ones(len(table), dtype=bool)
    intervals = []
    previous_end = None
    for cycle in cycles:
        start, end = cycle_source_interval(cycle)
        if previous_end is not None and start < previous_end:
            raise ValueError(f"Overlapping cycle interval ({start}, {end})")
        # The shared pose anchors the angle difference but belongs to the ending attempt.
        side = "right" if start == previous_end else "left"
        previous_end = end
        segment = samples[np.searchsorted(times, start):np.searchsorted(times, end, side="right")]
        onset = _motion_onset(segment, start, meta.get("axis_error_max_gap_sec", 0.5),
                              meta.get("neutral_deg", 5.0))
        if onset is not None:
            keep[np.searchsorted(stamps, start, side=side):np.searchsorted(stamps, onset)] = False
            intervals.append((start, onset))
    return table[keep], intervals
