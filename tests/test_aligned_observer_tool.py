"""Synthetic asynchronous comparison only; never exercise motor transports."""

import importlib.util
import io
import math
import subprocess
import sys
from contextlib import redirect_stderr
from copy import deepcopy
from pathlib import Path
from unittest.mock import patch

from test_feedback_runtime import FixtureCase

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("aligned_comparison", ROOT / "tools/compare_aligned_observers.py")
comparison = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(comparison)


class AlignedObserverToolTests(FixtureCase):
    def setUp(self):
        super().setUp()
        self.profile.engineering = self.profile.mass_confirmed = True
        self.profile.experimental_damping = dict(
            authorized=True, unloaded_confirmed=True, max_mw=None, native_button_required=True,
            threshold_mode="fixed", local_reference_enabled=False,
        )
        for axis, policy in zip(self.profile.axes, self.profile.policy):
            axis["t_max"] = 28  # Synthetic fixture; not a motor specification.
            policy.update(filter_s=1 / 15, acceleration_filter_s=0.1, deadzone_nm=0.005,
                          velocity_margin=0, acceleration_margin=0, confirm_s=0.1)

    def compare(self, **options):
        return comparison.compare(self.profile, **(dict(duration_s=2.5, center=[0.1] * 6) | options))

    def test_partial_review_reports_and_predicts_only_the_eligible_axis(self):
        self.profile.commissioning = dict(
            fixed_threshold_status="partially_measured",
            fixed_threshold_review=dict(basis="Synthetic eligibility fixture, not hardware tuning", axes=[5]),
        )
        result = self.compare(amplitude_deg=0, load_nm=[1] * 6)
        for observer in result["observers"].values():
            self.assertTrue(observer["damping_output_permitted"])
            self.assertEqual(observer["damping_output_permitted_axes"], [False] * 5 + [True, False])
            self.assertEqual(observer["predicted_max_mw"][:5], [0] * 5)
            self.assertGreater(observer["predicted_max_mw"][5], 0)

    def test_staggered_j3_motion_improves_coupled_residuals_and_keeps_profile_unchanged(self):
        before = deepcopy((self.profile.data, self.profile.policy, self.profile.axes,
                           self.profile.experimental_damping))
        files = {path: path.read_bytes() for path in self.root.rglob("*") if path.is_file()}
        with patch("stararm_lumos_feedback.transport.CanMonitor.__init__", side_effect=AssertionError("hardware")), \
             patch("stararm_lumos_feedback.transport.Fashionstar.__init__", side_effect=AssertionError("hardware")):
            result = self.compare()
        self.assertEqual(before, (self.profile.data, self.profile.policy, self.profile.axes,
                                  self.profile.experimental_damping))
        self.assertEqual(files, {path: path.read_bytes() for path in self.root.rglob("*") if path.is_file()})
        self.assertTrue(result["synthetic_only"])
        self.assertFalse(result["hardware_output"] or result["input_profile_modified"] or result["baseline_learning"])
        self.assertEqual(result["source_rates_hz"], [200] * 6)
        self.assertEqual(len(set(result["source_phases_s"])), 6)
        old, aligned = (result["observers"][name] for name in ("filtered_acceleration", "aligned_rnea"))
        for i in (1, 2, 3):
            self.assertGreater(old["max_filtered_residual_nm"][i], 0.005)
            self.assertEqual(old["predicted_max_mw"][i], 0)
            self.assertLess(aligned["max_filtered_residual_nm"][i], old["max_filtered_residual_nm"][i] * 0.1)
            self.assertEqual(aligned["predicted_max_mw"][i], 0)
        self.assertGreater(aligned["reason_counts"].get("waiting_history", 0), 0)
        for observer in (old, aligned):
            self.assertEqual(observer["fixed_threshold_status"], "not_measured")
            self.assertEqual(observer["damping_output_permitted_axes"], [False] * 7)
            self.assertFalse(observer["damping_output_permitted"])
            self.assertGreater(observer["state_counts"].get("observing_unmeasured", 0), 0)

    def test_quantized_coupled_motion_with_mixed_source_rates(self):
        result = self.compare(moving_axes=(1, 2, 3), quantized=True, source_rates_hz=(200, 400) * 3)
        old, aligned = (result["observers"][name] for name in ("filtered_acceleration", "aligned_rnea"))
        self.assertLess(sum(aligned["max_filtered_residual_nm"]), sum(old["max_filtered_residual_nm"]) * 0.15)
        self.assertTrue(any("not measured manufacturer timing" in note for note in result["limitations"]))
        self.assertTrue(any("nearest-code" in note for note in result["limitations"]))

    def test_stationary_external_load_is_not_subtracted_or_learned(self):
        load = [0.1, 0.3, -0.7, 0.2, -0.1, 0.15]
        result = self.compare(frequency_hz=0, load_nm=load)
        for observer in result["observers"].values():
            for actual, expected, power in zip(observer["final_comparable_filtered_residual_nm"], load,
                                               observer["predicted_max_mw"]):
                self.assertAlmostEqual(actual, expected, places=8)
                self.assertEqual(power, 0)
        self.assertFalse(result["baseline_learning"])

    def test_declared_source_gap_is_reported_and_comparison_resumes_after_valid_warmup(self):
        result = self.compare(duration_s=3.0, gap_at_s=0.7, gap_duration_s=0.2)
        self.assertGreater(result["compared_samples"], 0)
        self.assertGreater(result["source_samples_dropped"], 0)
        self.assertGreater(result["injected_gap_control_ticks"], 0)
        for observer in result["observers"].values():
            self.assertGreater(observer["expected_model_rejections"].get("feedback_not_new", 0), 0)
            self.assertGreater(observer["state_counts"].get("model_invalid", 0), 0)

    def test_no_shared_valid_window_is_an_error_instead_of_zero_residual(self):
        with self.assertRaisesRegex(ValueError, "No comparable post-warmup samples"):
            self.compare(duration_s=2, gap_at_s=0.8, gap_duration_s=0.8)

    def test_guard_failure_is_not_silently_excluded(self):
        self.profile.axes[0]["v_max"] = 100_000
        with self.assertRaisesRegex(ValueError, "rejected synthetic data.*velocity_outside_model_range"):
            self.compare(frequency_hz=0, quantized=True)

    def test_inputs_have_bounded_finite_domain(self):
        for options in ({"duration_s": 31}, {"duration_s": math.nan}, {"frequency_hz": math.inf},
                        {"source_rates_hz": (4000,) * 6}, {"source_rates_hz": (True,) * 6},
                        {"moving_axes": (2, 2)}, {"quantized": 1}, {"gap_at_s": 2.4},
                        {"load_nm": [math.nan] * 6}, {"center": [2] * 6}):
            with self.subTest(options=options), self.assertRaises(ValueError):
                self.compare(**options)

    def test_cli_offers_no_device_or_file_output_and_import_has_no_hardware_side_effects(self):
        for flag in ("--output", "--connect", "--record", "--caps"):
            with self.subTest(flag=flag), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                comparison.main(["--profile", "unused.json", flag, "unused"])
        code = (
            "import runpy,sys; runpy.run_path('tools/compare_aligned_observers.py',run_name='audit_import'); "
            "assert not {'serial','can','startouch','startouchclass','fashionstar_uart_sdk'} & sys.modules.keys()"
        )
        subprocess.run([sys.executable, "-B", "-c", code], cwd=ROOT, check=True, capture_output=True)
