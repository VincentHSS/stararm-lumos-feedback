"""Pure CAN-history timing tests; no buses, motors, or source configuration writes."""

import importlib.util
import math
from copy import deepcopy
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

from test_feedback_runtime import FixtureCase

from stararm_lumos_feedback.aligned_dynamics import AlignedArmDynamics

SPEC = importlib.util.spec_from_file_location(
    "aligned_test_trajectory", Path(__file__).resolve().parents[1] / "tools/compare_dynamic_observers.py",
)
trajectory = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(trajectory)


class AlignedDynamicsTests(FixtureCase):
    def setUp(self):
        super().setUp()
        self.center = [0.1] * 6
        self.phases = [i * 0.001 for i in range(6)]
        self.observer = AlignedArmDynamics(self.profile, max_gap_s=0.05)

    def sample_group(self, t, sequence, *, quantized=False, load=None, frequency=0.5):
        return trajectory.synthetic_samples(
            self.profile, t, sequence, moving_axes=(1, 2, 3), amplitude=math.radians(20),
            frequency=frequency, center=self.center, load=[0] * 6 if load is None else load,
            quantized=quantized,
        )

    def histories(self, until=0.1, *, phases=None, period=0.01, **options):
        phases = self.phases if phases is None else phases
        rows = []
        for i, phase in enumerate(phases):
            rows.append([
                self.sample_group(t, n + 1, **options)[i]
                for n in range(math.ceil(until / period) + 1)
                if (t := phase + n * period) <= until + 1e-12
            ])
        return rows, tuple(row[-1] for row in rows)

    def update(self, history, latest, now=None):
        return self.observer.update(history, latest, now=now if now is not None else max(s.stamp for s in latest) + 0.001)

    def test_asynchronous_phases_use_common_historical_q_v_t_and_centered_a(self):
        history, latest = self.histories()
        before = deepcopy((history, latest))
        frame = self.update(history, latest)
        self.assertEqual(before, (history, latest))
        self.assertEqual(self.observer.reason, "ready")
        self.assertAlmostEqual(frame["kernel_timestamp"], min(s.kernel_timestamp for s in latest) - 0.01)
        t = frame["kernel_timestamp"] - 1000
        expected = self.sample_group(t, 999)
        for i in range(6):
            self.assertAlmostEqual(frame["q_sdk"][i], expected[i].q, delta=0.0001)
            self.assertAlmostEqual(frame["velocity"][i], expected[i].velocity, delta=0.0002)
            self.assertAlmostEqual(frame["measured_nm"][i], expected[i].torque, delta=0.003)
            self.assertAlmostEqual(frame["residual_nm"][i], 0, delta=0.006)
        self.assertGreater(frame["age_s"], frame["half_window_s"])
        self.assertAlmostEqual(frame["dt_s"], 0.01)
        self.assertNotIn("sequence", frame)  # Not a fabricated fresh Sample.

    def test_centered_alignment_improves_asynchronous_backward_difference(self):
        aligned, backward = 0.0, 0.0
        history, _ = self.histories(until=1.5)
        for end in range(12, 151, 4):
            rows = [row[max(0, end - 12):end] for row in history]
            latest = tuple(row[-1] for row in rows)
            frame = self.update(rows, latest)
            self.assertIsNotNone(frame)
            a = [(row[-1].velocity - row[-2].velocity) / (row[-1].kernel_timestamp - row[-2].kernel_timestamp)
                 for row in rows]
            theory = self.profile.model.evaluate([s.q for s in latest], [s.velocity for s in latest], a)
            aligned += sum(x * x for x in frame["residual_nm"])
            backward += sum((s.torque - model) ** 2 for s, model in zip(latest, theory))
        self.assertLess(aligned, backward * 0.15)

    def test_constant_external_load_remains_at_stationary_pose(self):
        load = [0.1, 0.3, -0.4, 0.2, 0, -0.1]
        history, latest = self.histories(frequency=0, load=load)
        frame = self.update(history, latest)
        for actual, expected in zip(frame["residual_nm"], load):
            self.assertAlmostEqual(actual, expected, places=10)

    def test_quantization_is_finite_and_does_not_claim_zero_error(self):
        for axis in self.profile.axes:
            axis["t_max"] = 28
        history, latest = self.histories(quantized=True)
        frame = self.update(history, latest)
        self.assertTrue(all(math.isfinite(x) for x in frame["residual_nm"]))
        self.assertGreater(max(abs(x) for x in frame["residual_nm"]), 1e-5)
        self.assertLess(max(abs(x) for x in frame["residual_nm"]), 0.3)

    def test_explicit_epoch_waits_for_new_history_without_moving_floor_forever(self):
        history, latest = self.histories(until=0.05)
        self.observer.reset(latest)
        self.assertIsNone(self.update(history, latest))
        for until in (0.06, 0.07, 0.08, 0.09):
            history, current = self.histories(until=until)
            frame = self.update(history, current)
        self.assertIsNotNone(frame)
        for floor, sources in zip(latest, frame["source_sequences"]):
            self.assertTrue(all(sequence >= floor.sequence for sequence in sources))

    def test_repeated_center_invalidates_and_cannot_accumulate_dt(self):
        history, latest = self.histories()
        self.assertIsNotNone(self.update(history, latest))
        self.assertIsNone(self.update(history, latest))
        self.assertEqual(self.observer.reason, "alignment_time_not_new")
        history, latest = self.histories(until=0.14)
        frame = self.update(history, latest)
        self.assertIsNotNone(frame)
        self.assertAlmostEqual(frame["dt_s"], 0.01)

    def test_gap_between_observations_resets_epoch_without_a_cross_gap_derivative(self):
        history, latest = self.histories()
        self.assertIsNotNone(self.update(history, latest))
        history, latest = self.histories(until=0.2)
        self.assertIsNone(self.update(history, latest))
        self.assertEqual(self.observer.reason, "alignment_gap")
        history, latest = self.histories(until=0.24)
        self.assertIsNotNone(self.update(history, latest))

    def test_gap_inside_interpolation_bracket_is_rejected(self):
        history, latest = self.histories(phases=[0] * 6)
        history[0] = [history[0][0], history[0][-1]]
        self.assertIsNone(self.update(history, latest))
        self.assertEqual(self.observer.reason, "history_gap")

    def test_source_age_is_checked_even_when_latest_is_fresh(self):
        history, latest = self.histories(phases=[0] * 6)
        history[0] = [replace(s, stamp=s.stamp - 0.2) if s.sequence < latest[0].sequence else s
                      for s in history[0]]
        self.assertIsNone(self.update(history, latest))
        self.assertEqual(self.observer.reason, "source_not_fresh")

    def test_latest_freshness_and_guard_limits_remain_mandatory(self):
        for change, reason in (({"stamp": 9}, "source_not_fresh"),
                               ({"stamp": 11}, "source_not_fresh"),
                               ({"velocity": 100}, "source_velocity_outside_model_range"),
                               ({"q": 10}, "source_position_outside_limits"),
                               ({"temperature": 80}, "source_overtemperature")):
            with self.subTest(change=change):
                self.observer.reset()
                history, latest = self.histories()
                now = max(s.stamp for s in latest) + 0.001
                latest = list(latest)
                latest[0] = replace(latest[0], **change)
                self.assertIsNone(self.update(history, latest, now))
                self.assertEqual(self.observer.reason, reason)

    def test_clock_conversion_jitter_passes_but_multimillisecond_jump_resets(self):
        for jitter, accepted in ((0.0001, True), (0.005, False)):
            with self.subTest(jitter=jitter):
                self.observer.reset()
                history, latest = self.histories()
                history[0] = [replace(s, stamp=s.stamp - jitter) for s in history[0]]
                latest = (history[0][-1], *latest[1:])
                frame = self.update(history, latest)
                self.assertEqual(frame is not None, accepted)
                if not accepted:
                    self.assertEqual(self.observer.reason, "clock_discontinuity")
                else:
                    self.assertEqual(frame["clock_offset_tolerance_s"], 0.001)

    def test_uniform_kernel_clock_jump_is_detected_against_previous_observation(self):
        history, latest = self.histories()
        self.assertIsNotNone(self.update(history, latest))
        history, latest = self.histories(until=0.11)
        history = [[replace(s, kernel_timestamp=s.kernel_timestamp + 0.005) for s in row] for row in history]
        latest = tuple(row[-1] for row in history)
        self.assertIsNone(self.update(history, latest))
        self.assertEqual(self.observer.reason, "clock_discontinuity")

    def test_history_newer_than_snapshot_is_not_used(self):
        history, latest = self.histories()
        first = self.update(history, latest)
        self.observer.reset()
        for i, row in enumerate(history):
            row.append(replace(latest[i], sequence=latest[i].sequence + 1, kernel_timestamp=1000.11,
                               stamp=10.11, torque=math.nan))
        second = self.update(history, latest)
        self.assertEqual(first, second)

    def test_insufficient_brackets_never_extrapolate(self):
        history, latest = self.histories()
        history[0] = history[0][-1:]
        with patch.object(self.profile.model, "evaluate") as model:
            self.assertIsNone(self.update(history, latest))
            model.assert_not_called()
        self.assertEqual(self.observer.reason, "waiting_history")

    def test_supported_variable_sampling_rates_use_configured_symmetric_window(self):
        # Slower synthetic receives need space for both the centered window
        # and its interpolation brackets inside the unchanged freshness gate.
        for axis in self.profile.axes:
            axis["max_age_s"] = 0.25
        for rate in (20, 50, 100):
            with self.subTest(rate=rate):
                self.profile.session["fps"] = rate
                self.observer = AlignedArmDynamics(self.profile, max_gap_s=0.11)
                history, latest = self.histories(until=0.3, period=1 / rate)
                frame = self.update(history, latest)
                self.assertIsNotNone(frame)
                self.assertAlmostEqual(frame["half_window_s"], 1 / rate)
                self.assertLess(max(abs(x) for x in frame["residual_nm"]), 0.15)

    def test_nonfinite_model_and_acceleration_range_invalidate_observation(self):
        history, latest = self.histories()
        with patch.object(self.profile.model, "evaluate", return_value=[math.nan] * 6):
            self.assertIsNone(self.update(history, latest))
        self.assertEqual(self.observer.reason, "nonfinite_model")
        self.observer.reset()
        self.profile.axes[2]["max_acceleration"] = 0.001
        self.assertIsNone(self.update(history, latest))
        self.assertEqual(self.observer.reason, "aligned_acceleration_outside_model_range")

    def test_malformed_or_unbounded_api_input_is_rejected(self):
        history, latest = self.histories()
        for bad in (history[:5], [history[0] * 30] + history[1:]):
            with self.assertRaises(ValueError):
                self.update(bad, latest)
        with self.assertRaises(ValueError):
            self.update(history, latest, now=math.nan)

    def test_missing_history_and_impossible_window_are_explicit(self):
        history, latest = self.histories()
        self.assertIsNotNone(self.update(history, latest))
        self.assertIsNone(self.update(None, latest))
        self.assertEqual(self.observer.reason, "missing_history")
        self.profile.session["fps"] = 10
        with self.assertRaisesRegex(ValueError, "freshness bound"):
            AlignedArmDynamics(self.profile, max_gap_s=0.05)
