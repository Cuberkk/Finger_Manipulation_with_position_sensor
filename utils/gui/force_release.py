"""Detect full release and loss of individual finger contact from corrected forces."""
from __future__ import annotations

from collections.abc import Mapping
import math
from numbers import Real


_FINGERS = ("thumb", "index", "middle")


def _finite_real(value) -> float | None:
    if isinstance(value, bool) or not isinstance(value, Real):
        return None
    try:
        number = float(value)
    except (ValueError, OverflowError):
        return None
    return number if math.isfinite(number) else None


def _finger_magnitudes(fingers, now, max_age_sec) -> dict[str, float] | None:
    """Compute F_total for each finger when all three samples are valid and recent.

    Each snapshot entry contains ``value=(Fx, Fy, Fz, source_timestamp)`` and a
    monotonic ``arrival`` time. Freshness uses arrival, independent of source
    clocks. Unknown, stale or invalid samples return ``None``, never zero.
    """
    now = _finite_real(now)
    max_age_sec = _finite_real(max_age_sec)
    if (not isinstance(fingers, Mapping) or now is None or max_age_sec is None
            or max_age_sec <= 0):
        return None

    magnitudes = {}
    for name in _FINGERS:
        sample = fingers.get(name)
        if not isinstance(sample, Mapping):
            return None
        arrival = _finite_real(sample.get("arrival"))
        if arrival is None or not 0 <= now - arrival <= max_age_sec:
            return None
        values = sample.get("value")
        if isinstance(values, (str, bytes, Mapping)):
            return None
        try:
            if len(values) != 4:
                return None
            components = tuple(_finite_real(values[index]) for index in range(4))
        except (TypeError, IndexError, KeyError):
            return None
        if any(component is None for component in components):
            return None
        magnitudes[name] = math.hypot(*components[:3])
    return magnitudes if math.isfinite(sum(magnitudes.values())) else None


def total_force_magnitude(fingers, now, max_age_sec=0.5) -> float | None:
    """Return the sum of three fresh force norms, or None for unknown grip."""
    magnitudes = _finger_magnitudes(fingers, now, max_age_sec)
    return sum(magnitudes.values()) if magnitudes is not None else None


def grip_observation(fingers, now, *, max_age_sec, release_force_threshold_n,
                     micro_gait_force_threshold_n=None) -> dict | None:
    """Use the same force sample rules for callback and snapshot consumers."""
    magnitudes = _finger_magnitudes(fingers, now, max_age_sec)
    if magnitudes is None:
        return None
    total = sum(magnitudes.values())
    observation = {
        "arrival": max(fingers[name]["arrival"] for name in _FINGERS),
        "released": total <= release_force_threshold_n,
        "force_sum_magnitude_n": total,
        "source_timestamp_sec": max(fingers[name]["value"][-1] for name in _FINGERS),
    }
    if micro_gait_force_threshold_n is not None and not observation["released"]:
        finger = min(magnitudes, key=magnitudes.get)
        if magnitudes[finger] <= micro_gait_force_threshold_n:
            observation["low_force"] = {
                "finger": finger,
                "force_n": magnitudes[finger],
                "source_timestamp_sec": fingers[finger]["value"][-1],
            }
    return observation
