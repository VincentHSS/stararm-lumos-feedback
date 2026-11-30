"""Six-axis inverse dynamics at a common historical CAN receive time.

This observer consumes immutable, already validated real samples. It neither
constructs synthetic Samples nor authorizes motion/output. Every interpolation
is bracketed by received data; freshness always uses the original monotonic
sample stamps. Kernel time supplies alignment, not renewed freshness.
"""

import bisect
import math

MAX_HISTORY_SAMPLES = 256
CLOCK_OFFSET_TOLERANCE_S = 0.001


class AlignedArmDynamics:
    def __init__(self, profile, max_gap_s):
        fps = profile.session.get("fps", 30)
        if type(fps) is not int or not 1 <= fps <= 100:
            raise ValueError("Aligned dynamics requires integer fps in 1..100")
        if type(max_gap_s) not in (int, float) or not math.isfinite(max_gap_s) or max_gap_s <= 0:
            raise ValueError("Aligned dynamics requires a finite positive gap bound")
        self.profile, self.max_gap_s = profile, max_gap_s
        self.half_window_s = 1 / fps
        if 2 * self.half_window_s >= min(axis["max_age_s"] for axis in profile.axes[:6]):
            raise ValueError("Aligned dynamics two-sided window must fit inside every arm freshness bound")
        self.reset()

    @staticmethod
    def _six(latest):
        if not isinstance(latest, (tuple, list)) or len(latest) not in (6, 7):
            raise ValueError("latest must contain six arm samples, optionally followed by a gripper")
        return latest[:6]

    def reset(self, latest=None):
        self._time = None
        self._clock_offset = None
        self._floors = [0] * 6
        if latest is not None:
            for i, sample in enumerate(self._six(latest)):
                sequence = getattr(sample, "sequence", None)
                if type(sequence) is int and sequence > 0:
                    self._floors[i] = sequence
        self.reason = "reset"

    def _invalid(self, reason, latest):
        self.reset(latest)
        self.reason = reason
        return None

    def _waiting(self, latest):
        # Advancing the floor on every initial wait would prevent ever
        # collecting the full two-sided window. A broken active window does
        # start a new epoch and cannot preserve an old observation cursor.
        if self._time is not None:
            return self._invalid("waiting_history", latest)
        self.reason = "waiting_history"
        return None

    def _valid_sample(self, sample, i, now):
        values = [getattr(sample, name, None) for name in
                  ("q", "velocity", "torque", "temperature", "stamp", "kernel_timestamp")]
        if any(type(x) not in (int, float) or not math.isfinite(x) for x in values):
            return "nonfinite_or_missing_source"
        if type(sample.sequence) is not int or sample.sequence <= 0:
            return "invalid_source_sequence"
        axis = self.profile.axes[i]
        if not 0 <= now - sample.stamp <= axis["max_age_s"]:
            return "source_not_fresh"
        if abs(sample.velocity) > axis["max_velocity"]:
            return "source_velocity_outside_model_range"
        if sample.temperature >= axis["max_temperature_c"]:
            return "source_overtemperature"
        lo, hi = self.profile.limits[0][i], self.profile.limits[1][i]
        if not lo - axis["limit_margin"] <= sample.q <= hi + axis["limit_margin"]:
            return "source_position_outside_limits"
        return None

    @staticmethod
    def _bracket(samples, times, query):
        index = bisect.bisect_left(times, query)
        if index < len(times) and times[index] == query:
            return index, index
        if index == 0 or index == len(times):
            return None
        return index - 1, index

    @staticmethod
    def _interpolate(samples, bracket, query, field):
        lower, upper = (samples[index] for index in bracket)
        if lower is upper:
            return getattr(lower, field)
        fraction = (query - lower.kernel_timestamp) / (upper.kernel_timestamp - lower.kernel_timestamp)
        return getattr(lower, field) + fraction * (getattr(upper, field) - getattr(lower, field))

    def update(self, history, latest, *, now):
        latest = self._six(latest)
        if history is None:
            return self._invalid("missing_history", latest)
        if not isinstance(history, (list, tuple)) or len(history) != 6:
            raise ValueError("history must contain six bounded per-axis sample sequences")
        if any(not isinstance(row, (list, tuple)) or len(row) > MAX_HISTORY_SAMPLES for row in history):
            raise ValueError("Each history must be a sequence of at most 256 real samples")
        if type(now) not in (int, float) or not math.isfinite(now):
            raise ValueError("now must be finite monotonic time")
        for i, sample in enumerate(latest):
            reason = self._valid_sample(sample, i, now)
            if reason:
                return self._invalid(reason, latest)
            if sample.sequence < self._floors[i]:
                return self._invalid("latest_before_epoch", latest)
        end = min(sample.kernel_timestamp for sample in latest)
        center = end - self.half_window_s
        start = center - self.half_window_s
        if self._time is not None:
            if center <= self._time:
                return self._invalid("alignment_time_not_new", latest)
            if center - self._time > self.max_gap_s:
                return self._invalid("alignment_gap", latest)
        q, velocity, acceleration, torque, source_sequences, center_stamps = ([] for _ in range(6))
        offsets = [s.kernel_timestamp - s.stamp for s in latest]
        for i, (row, boundary) in enumerate(zip(history, latest)):
            # A later monitor receive must not leak beyond the protected
            # snapshot. A new authorization epoch must not reuse old history.
            if any(type(getattr(s, "sequence", None)) is not int for s in row):
                return self._invalid("invalid_source_sequence", latest)
            samples = [s for s in row if self._floors[i] <= s.sequence <= boundary.sequence]
            if not samples:
                return self._waiting(latest)
            if any(type(getattr(s, "kernel_timestamp", None)) not in (int, float)
                   or not math.isfinite(s.kernel_timestamp) for s in samples):
                return self._invalid("nonfinite_or_missing_source", latest)
            if any(a.sequence >= b.sequence or a.kernel_timestamp >= b.kernel_timestamp
                   for a, b in zip(samples, samples[1:])):
                return self._invalid("history_not_monotonic", latest)
            if samples[-1].kernel_timestamp > boundary.kernel_timestamp:
                return self._invalid("history_beyond_snapshot_time", latest)
            times = [s.kernel_timestamp for s in samples]
            brackets = [self._bracket(samples, times, t) for t in (start, center, end)]
            if any(bracket is None for bracket in brackets):
                return self._waiting(latest)
            used = samples[brackets[0][0]:brackets[2][1] + 1]
            for source in used:
                reason = self._valid_sample(source, i, now)
                if reason:
                    return self._invalid(reason, latest)
                offsets.append(source.kernel_timestamp - source.stamp)
            if any(b.kernel_timestamp - a.kernel_timestamp > self.max_gap_s
                   or b.stamp <= a.stamp or b.stamp - a.stamp > self.max_gap_s
                   for a, b in zip(used, used[1:])):
                return self._invalid("history_gap", latest)
            q.append(self._interpolate(samples, brackets[1], center, "q"))
            velocity.append(self._interpolate(samples, brackets[1], center, "velocity"))
            torque.append(self._interpolate(samples, brackets[1], center, "torque"))
            acceleration.append((self._interpolate(samples, brackets[2], end, "velocity")
                                 - self._interpolate(samples, brackets[0], start, "velocity"))
                                / (2 * self.half_window_s))
            center_stamps.append(self._interpolate(samples, brackets[1], center, "stamp"))
            source_sequences.append([s.sequence for s in used])
        # Two separate time calls in CanMonitor can introduce small conversion
        # jitter. This bound diagnoses clock changes; it never extends age.
        if self._clock_offset is not None:
            offsets.append(self._clock_offset)
        if max(offsets) - min(offsets) > CLOCK_OFFSET_TOLERANCE_S:
            return self._invalid("clock_discontinuity", latest)
        if any(abs(value) > axis["max_acceleration"] for value, axis in zip(acceleration, self.profile.axes)):
            return self._invalid("aligned_acceleration_outside_model_range", latest)
        model_q = [self.profile.to_model(i, value) for i, value in enumerate(q)]
        if not all(math.isfinite(x) for values in (q, model_q, velocity, acceleration, torque) for x in values):
            return self._invalid("nonfinite_aligned_state", latest)
        model = self.profile.model.evaluate(model_q, velocity, acceleration)
        if len(model) != 6 or not all(type(x) in (int, float) and math.isfinite(x) for x in model):
            return self._invalid("nonfinite_model", latest)
        residual = [actual - expected for actual, expected in zip(torque, model)]
        if not all(math.isfinite(x) for x in residual):
            return self._invalid("nonfinite_residual", latest)
        dt = self.half_window_s if self._time is None else center - self._time
        self._time, self._clock_offset = center, sum(offsets) / len(offsets)
        self.reason = "ready"
        return dict(q_sdk=q, q_urdf=model_q, velocity=velocity, acceleration=acceleration,
                    measured_nm=torque, model_nm=model, residual_nm=residual,
                    kernel_timestamp=center, half_window_s=self.half_window_s, dt_s=dt,
                    age_s=max(now - stamp for stamp in center_stamps), source_sequences=source_sequences,
                    clock_offset_tolerance_s=CLOCK_OFFSET_TOLERANCE_S)
