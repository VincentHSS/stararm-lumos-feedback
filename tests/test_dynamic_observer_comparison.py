"""Physically consistent synthetic trajectories; no device or runtime changes."""

import importlib.util
import io
import math
import subprocess
import sys
from contextlib import redirect_stderr
from copy import deepcopy
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

from test_feedback_runtime import FixtureCase

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("dynamic_comparison", ROOT / "tools/compare_dynamic_observers.py")
comparison = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(comparison)


class DynamicObserverComparisonTests(FixtureCase):
    def setUp(self):
        super().setUp()
        self.profile.engineering = self.profile.mass_confirmed = True
        self.profile.experimental_damping = dict(
            authorized=True, unloaded_confirmed=True, max_mw=None, native_button_required=True,
            threshold_mode="fixed", local_reference_enabled=False,
        )
        for axis, policy in zip(self.profile.axes, self.profile.policy):
            axis["t_max"] = 100  # Synthetic body is not a Lumos motor specification.
            policy.update(filter_s=1 / 15, acceleration_filter_s=0.1, deadzone_nm=0.005,
                          velocity_margin=0, acceleration_margin=0, confirm_s=0.1)

    def compare(self, **options):
        return comparison.compare(self.profile, duration_s=4, center=[0.1] * 6, **options)

    def test_partial_review_reports_and_predicts_only_the_eligible_axis(self):
        self.profile.commissioning = dict(
            fixed_threshold_status="partially_measured",
            fixed_threshold_review=dict(basis="Synthetic eligibility fixture, not hardware tuning", axes=[5]),
        )
        result = self.compare(amplitude_deg=0, load_nm=[1] * 6)
        self.assertTrue(result["damping_output_permitted"])
        self.assertEqual(result["damping_output_permitted_axes"], [False] * 5 + [True, False])
        self.assertEqual(result["production_predicted_max_mw"][:5], [0] * 5)
        self.assertGreater(result["production_predicted_max_mw"][5], 0)

    def test_moving_j3_generates_false_residual_on_stationary_coupled_axes(self):
        before = deepcopy((self.profile.data, self.profile.policy, self.profile.axes))
        with patch("stararm_lumos_feedback.transport.CanMonitor.__init__", side_effect=AssertionError("hardware")), \
             patch("stararm_lumos_feedback.transport.Fashionstar.__init__", side_effect=AssertionError("hardware")):
            result = self.compare(moving_axes=(2,))
        self.assertEqual(before, (self.profile.data, self.profile.policy, self.profile.axes))
        self.assertTrue(result["synthetic_only"])
        self.assertFalse(result["hardware_output"] or result["policy_modified"] or result["baseline_learning"])
        self.assertEqual(result["fixed_threshold_status"], "not_measured")
        self.assertFalse(result["damping_output_permitted"])
        self.assertEqual(result["damping_output_permitted_axes"], [False] * 7)
        self.assertLess(result["peak_speed_deg_s"], 100)
        self.assertEqual(result["moving_axes"], [3])
        for i in (1, 2, 3):
            self.assertGreater(result["production_max_filtered_residual_nm"][i], 0.005)
            self.assertEqual(result["production_predicted_max_mw"][i], 0)
            self.assertLess(result["candidate_max_filtered_residual_nm"][i],
                            result["production_max_filtered_residual_nm"][i] * 0.15)

    def test_quantized_coupled_motion_remains_a_diagnostic_with_noise_limitations(self):
        # Finer synthetic torque coding keeps this test about derivative/pose
        # quantization rather than the deliberately large 100-Nm fixture range.
        for axis in self.profile.axes:
            axis["t_max"] = 28
        result = self.compare(moving_axes=(1, 2, 3), quantized=True)
        self.assertTrue(result["quantized"])
        self.assertLess(sum(result["candidate_max_filtered_residual_nm"]),
                        sum(result["production_max_filtered_residual_nm"]) * 0.4)
        self.assertTrue(any("nearest-code" in item for item in result["limitations"]))
        self.assertTrue(any("unequal per-axis" in item for item in result["limitations"]))
        self.assertTrue(any("guards" in item for item in result["limitations"]))

    def test_constant_external_load_at_stationary_pose_is_not_learned_away(self):
        load = [0, 0.4, -0.7, 0.2, 0, 0]
        result = self.compare(frequency_hz=0, load_nm=load)
        for channel in ("production_final_filtered_residual_nm", "candidate_final_filtered_residual_nm"):
            for value, expected in zip(result[channel], load):
                self.assertAlmostEqual(value, expected, places=8)
        self.assertEqual(result["production_predicted_max_mw"], [0] * 6)
        self.assertFalse(result["baseline_learning"])

    def samples(self, t, sequence):
        return comparison.synthetic_samples(
            self.profile, t, sequence, moving_axes=(2,), amplitude=math.radians(20), frequency=0.5,
            center=[0.1] * 6, load=[0] * 6, quantized=False,
        )

    def test_gap_starts_new_segment_instead_of_differentiating_across_gap(self):
        observer = comparison.FiniteDifferenceResidual(self.profile, max_gap_s=0.05)
        self.assertIsNone(observer.update(self.samples(0, 1)))
        self.assertIsNotNone(observer.update(self.samples(0.01, 2)))
        with patch.object(self.profile.model, "evaluate", wraps=self.profile.model.evaluate) as model:
            group = self.samples(0.5, 3)
            model.reset_mock()
            self.assertIsNone(observer.update(group))
            model.assert_not_called()
        self.assertEqual(observer.gaps, 1)
        self.assertEqual(observer.filtered, [0] * 6)
        self.assertIsNotNone(observer.update(self.samples(0.51, 4)))
        result = self.compare(gap_at_s=1.5, gap_duration_s=0.2)
        self.assertEqual(result["candidate_gap_resets"], 1)

    def test_unequal_axis_timestamps_are_rejected_not_presented_as_aligned(self):
        observer = comparison.FiniteDifferenceResidual(self.profile, max_gap_s=0.05)
        observer.update(self.samples(0, 1))
        samples = list(self.samples(0.01, 2))
        samples[1] = replace(samples[1], stamp=samples[1].stamp - 0.001)
        with self.assertRaisesRegex(ValueError, "unequal per-axis timestamps"):
            observer.update(samples)
        self.assertIsNone(observer.previous)
        self.assertEqual(observer.filtered, [0] * 6)

    def test_finite_duration_ranges_and_decoder_overflow_fail_closed(self):
        for options in ({"duration_s": 31}, {"duration_s": math.inf}, {"frequency_hz": math.nan},
                        {"moving_axes": (6,)}, {"gap_at_s": 3.9, "gap_duration_s": 0.2}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                comparison.compare(self.profile, **({"duration_s": 4} | options))
        with self.assertRaisesRegex(ValueError, "refusing clipping"):
            comparison.quantize(29, 28, 12)

    def test_no_post_warmup_comparison_is_an_error_not_a_zero_residual_result(self):
        with self.assertRaisesRegex(ValueError, "No comparable post-warmup samples"):
            comparison.compare(self.profile, duration_s=2, gap_at_s=0.9, gap_duration_s=1.0)

    def test_profile_long_warmup_does_not_report_zero_output_as_comparable(self):
        for policy in self.profile.policy:
            policy["confirm_s"] = 3
        with self.assertRaisesRegex(ValueError, "No comparable post-warmup samples"):
            comparison.compare(self.profile, duration_s=2)

    def test_production_invalid_model_is_reported_instead_of_dropping_sample(self):
        # Extreme quantization decodes zero to a velocity outside the model
        # guard, despite the analytic trajectory itself being stationary.
        self.profile.axes[0]["v_max"] = 100_000
        with self.assertRaisesRegex(ValueError, "Production observer rejected synthetic data"):
            self.compare(frequency_hz=0, quantized=True)

    def test_cli_has_no_output_file_or_device_option(self):
        for flag in ("--output", "--connect", "--record"):
            with self.subTest(flag=flag), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                comparison.main(["--profile", "unused.json", flag, "unused"])
        code = (
            "import runpy,sys; runpy.run_path('tools/compare_dynamic_observers.py',run_name='audit_import'); "
            "assert not {'serial','can','startouch','startouchclass','fashionstar_uart_sdk'} & sys.modules.keys()"
        )
        subprocess.run([sys.executable, "-B", "-c", code], cwd=ROOT, check=True, capture_output=True)

    def test_original_comparison_rejects_an_aligned_profile_instead_of_mislabeling_the_algorithm(self):
        self.profile.experimental_damping["dynamics_observer"] = "aligned_rnea"
        with self.assertRaisesRegex(ValueError, "use compare_aligned_observers.py"):
            self.compare()
