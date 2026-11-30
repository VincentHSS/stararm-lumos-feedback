"""Synthetic fixed-threshold regressions; no hardware or tuned values."""

import math
from copy import deepcopy
from dataclasses import replace
from unittest.mock import patch

from test_feedback_runtime import FixtureCase

from stararm_lumos_feedback.control import Caps
from stararm_lumos_feedback.experimental import ExperimentalDampingController
from stararm_lumos_feedback.transport import Sample


class FixedThresholdDampingTests(FixtureCase):
    def setUp(self):
        super().setUp()
        self.profile.engineering = True
        self.profile.mass_confirmed = True
        self.profile.commissioning = dict(
            fixed_threshold_status="measured",
            fixed_threshold_review=dict(basis="Synthetic test fixture only; no hardware tuning claim."),
        )
        self.profile.experimental_damping = dict(
            authorized=True, unloaded_confirmed=True, max_mw=None, native_button_required=True,
            threshold_mode="fixed", local_reference_enabled=False,
        )
        self.now, self.sequence = 10.0, 0
        self.caps = Caps()
        self.control = ExperimentalDampingController(self.profile, self.caps, clock=lambda: self.now)
        self.target = [0.0] * 6 + [0.5]

    def frame(self, *, dt=0.02, residual=0.0, velocity=None, positions=None):
        self.now += dt
        self.sequence += 1
        positions = self.target if positions is None else positions
        velocity = [0.0] * 7 if velocity is None else velocity
        residual = [residual] * 7 if isinstance(residual, (int, float)) else residual
        q = [self.profile.to_model(i, value) for i, value in enumerate(positions[:6])]
        theory = self.profile.model.evaluate(q, velocity[:6], [0.0] * 6) + [0.0]
        return tuple(
            Sample(
                positions[i], velocity[i], theory[i] + residual[i], 30,
                self.now, self.sequence, -0.7014613048553252 if i == 6 else None,
                0.0 if i == 6 else None, self.now + 1000,
            )
            for i in range(7)
        )

    def update(self, *, admission=True, **kwargs):
        if admission is True:
            # Arrival and stationarity are intentionally absent. This gate is
            # exclusively native release plus a successful follow command.
            admission = dict(common_allowed=True)
        return self.control.update(
            self.frame(**kwargs), self.target, self.target, baseline_admission=admission,
        )

    def run_frames(self, count=40, **kwargs):
        for _ in range(count):
            self.update(**kwargs)
        return self.control.outputs(True)

    def test_unmeasured_fixed_thresholds_observe_large_residuals_but_never_output(self):
        for commissioning in (None, {}, {"fixed_threshold_status": "not_measured"}):
            with self.subTest(commissioning=commissioning):
                self.profile.commissioning = commissioning
                self.control = ExperimentalDampingController(self.profile, self.caps, clock=lambda: self.now)
                with patch.object(self.control.baseline, "update") as baseline:
                    power, holds = self.run_frames(residual=[0, 0.63, 2.2, 0, 0, 0, 1])
                baseline.assert_not_called()
                self.assertEqual((power, holds), ([0] * 7, [False] * 7))
                self.assertTrue(self.control.telemetry["model_valid"])
                self.assertGreater(abs(self.control.telemetry["filtered_residual_nm"][2]), 2)
                self.assertEqual(self.control.telemetry["model_nm"][6], 0)
                self.assertTrue(all(value is not None for value in self.control.telemetry["deadzone_nm"]))
                self.assertEqual(self.control.confirm, [0] * 7)
                self.assertEqual(self.control.active, [False] * 7)
                state = self.control.snapshot()
                self.assertEqual(state["state"], "observing_unmeasured")
                self.assertEqual(state["reason"], "fixed_thresholds_not_measured")
                self.assertFalse(state["fixed_threshold_ready"])
                self.assertEqual(state["fixed_threshold_ready_axes"], [False] * 7)
                self.assertFalse(state["startup_baseline_required"])
                self.assertEqual(state["baseline_ready_axes"], [False] * 7)

    def test_unmeasured_output_boundary_clears_stale_power_without_erasing_diagnostics(self):
        self.profile.commissioning = {}
        self.control = ExperimentalDampingController(self.profile, self.caps, clock=lambda: self.now)
        self.run_frames(residual=20)
        before = deepcopy(self.control.telemetry)
        self.control.power = [1200] * 7
        self.control.confirm = [2] * 7
        self.control.active = [True] * 7
        self.assertEqual(self.control.outputs(False), ([0] * 7, [False] * 7))
        self.assertEqual(self.control.power, [0] * 7)
        self.assertEqual(self.control.confirm, [0] * 7)
        self.assertEqual(self.control.active, [False] * 7)
        self.assertEqual(self.control.telemetry, before)

    def partially_measured(self, axes):
        self.profile.commissioning = dict(
            fixed_threshold_status="partially_measured",
            fixed_threshold_review=dict(
                basis="Synthetic per-axis test fixture only; no hardware tuning claim.", axes=axes,
            ),
        )
        self.control = ExperimentalDampingController(self.profile, self.caps, clock=lambda: self.now)

    def test_partial_review_only_permits_declared_axes_with_all_caps_and_residuals_high(self):
        for axes in ([1, 2], [6]):
            with self.subTest(axes=axes):
                self.partially_measured(axes)
                power, holds = self.run_frames(residual=20)
                ready = [i in axes for i in range(7)]
                self.assertEqual(power, [1200 if allowed else 0 for allowed in ready])
                self.assertEqual(holds, [False] * 7)
                state = self.control.snapshot()
                self.assertEqual(state["fixed_threshold_status"], "partially_measured")
                self.assertEqual(state["state"], "partially_measured")
                self.assertEqual(state["reason"], "fixed_thresholds_partially_measured")
                self.assertFalse(state["fixed_threshold_ready"])
                self.assertEqual(state["fixed_threshold_ready_axes"], ready)
                self.assertEqual(state["baseline_ready_axes"], ready)
                self.assertTrue(self.control.telemetry["model_valid"])
                self.assertTrue(all(value > 19 for value in self.control.telemetry["filtered_residual_nm"]))
                for i in range(7):
                    if not ready[i]:
                        self.assertEqual(self.control.confirm[i], 0)
                        self.assertEqual(self.control.release[i], 0)
                        self.assertEqual(self.control.stall[i], 0)
                        self.assertFalse(self.control.active[i])
                # Published mutable lists cannot broaden the bound declaration.
                state["fixed_threshold_ready_axes"][:] = [True] * 7
                self.assertEqual(self.control._ready_axes(), ready)

    def test_partial_output_boundary_clears_only_unreviewed_stale_power_and_state(self):
        self.partially_measured([1, 2])
        self.run_frames(residual=20)
        before = deepcopy(self.control.telemetry)
        self.control.power = [900] * 7
        self.control.confirm = [2] * 7
        self.control.release = [3] * 7
        self.control.stall = [4] * 7
        self.control.active = [True] * 7
        self.control.hold = True
        expected = [0, 900, 900, 0, 0, 0, 0]
        self.assertEqual(self.control.outputs(False), (expected, [False] * 7))
        self.assertEqual(self.control.power, expected)
        self.assertEqual(self.control.confirm, [0, 2, 2, 0, 0, 0, 0])
        self.assertEqual(self.control.release, [0, 3, 3, 0, 0, 0, 0])
        self.assertEqual(self.control.stall, [0, 4, 4, 0, 0, 0, 0])
        self.assertEqual(self.control.active, [False, True, True, False, False, False, False])
        self.assertFalse(self.control.hold)
        before["requested_mw"] = expected
        self.assertEqual(self.control.telemetry, before)

    def test_partial_review_keeps_coupled_model_and_shared_admission_guards(self):
        self.partially_measured([1, 2])
        self.run_frames(residual=20)
        samples = self.frame(
            residual=20, velocity=[0.2] * 6 + [0],
            positions=[0.01, -0.02, 0.03, -0.04, 0.05, -0.06, 0.5],
        )
        with patch.object(self.profile.model, "evaluate", wraps=self.profile.model.evaluate) as model:
            self.control.update(samples, self.target, self.target, baseline_admission=dict(common_allowed=True))
        model.assert_called_once_with(
            [self.profile.to_model(i, sample.q) for i, sample in enumerate(samples[:6])],
            [0.2] * 6, self.control.acceleration[:6],
        )
        self.assertEqual(self.control.telemetry["model_nm"][6], 0)
        # An invalid unreviewed joint still invalidates the whole-arm model.
        self.assertFalse(self.update(velocity=[11] + [0] * 6, residual=20))
        self.assertEqual(self.control.outputs(False)[0], [0] * 7)
        self.assertEqual(self.control.snapshot()["state"], "model_invalid")
        self.run_frames(residual=20)
        self.assertTrue(any(self.control.outputs(False)[0]))
        self.assertFalse(self.update(admission=dict(common_allowed=False), residual=20))
        self.assertEqual(self.control.outputs(False)[0], [0] * 7)
        self.assertEqual(self.control.snapshot()["state"], "waiting_native_unlock")

    def test_fixed_mode_does_not_learn_a_high_startup_load_or_claim_a_frozen_baseline(self):
        with patch.object(self.control.baseline, "update", wraps=self.control.baseline.update) as arm:
            gripper_estimator = self.control._baselines["gripper"]
            with patch.object(gripper_estimator, "update", wraps=gripper_estimator.update) as gripper:
                power, holds = self.run_frames(residual=20)
        arm.assert_not_called()
        gripper.assert_not_called()
        self.assertEqual(power, [1200] * 7)
        self.assertEqual(holds, [False] * 7)
        state = self.control.snapshot()
        self.assertEqual(state["threshold_mode"], "fixed")
        self.assertFalse(state["startup_baseline_required"])
        self.assertFalse(state["baseline_frozen"])
        self.assertFalse(state["baseline_collection_closed"])
        self.assertEqual(state["baseline_ready_axes"], [True] * 7)
        self.assertTrue(state["fixed_threshold_ready"])
        self.assertEqual(state["fixed_threshold_ready_axes"], [True] * 7)
        self.assertEqual(state["baseline"]["sample_count"], 0)
        self.assertIsNone(state["baseline"]["recommended_deadzone_nm"])
        self.assertEqual(state["state"], "active")
        self.assertIn("no learned baseline", state["threshold_policy"])
        self.assertFalse(state["automatic_hold_accepted"])

    def test_fixed_strategy_works_while_moving_without_arrival_or_stationary_window(self):
        admission = dict(
            common_allowed=True, allowed=False, reason="waiting_follow_target",
            groups={"arm": {"allowed": False}, "gripper": {"allowed": False}},
        )
        for index in range(35):
            self.update(
                residual=20, velocity=[0.2] * 7,
                positions=[0.004 * index] * 6 + [0.3 + 0.001 * index], admission=admission,
            )
        self.assertTrue(all(value > 0 for value in self.control.outputs(False)[0]))
        self.assertEqual(self.control.snapshot()["state"], "active")
        self.assertFalse(self.control.snapshot()["baseline_frozen"])

    def test_warmup_is_at_least_point_two_five_seconds_and_requires_new_frames(self):
        self.assertGreaterEqual(self.control.snapshot()["warmup_required_s"], 0.25)
        for _ in range(13):
            self.update(residual=20)
            self.assertEqual(self.control.outputs(False)[0], [0] * 7)
        self.assertAlmostEqual(self.control.snapshot()["warmup_s"], 0.24)
        self.assertEqual(self.control.snapshot()["state"], "warming_up")
        self.run_frames(count=5, residual=20)
        self.assertTrue(all(value > 0 for value in self.control.outputs(False)[0]))

    def test_fixed_threshold_is_exact_configured_deadzone_and_motion_allowance(self):
        velocity = [0.2, -0.3, 0.4, -0.5, 0.6, -0.7, 0.1]
        self.run_frames(velocity=velocity)
        expected = [
            policy["deadzone_nm"] + policy["velocity_margin"] * abs(value)
            for policy, value in zip(self.profile.policy, velocity)
        ]
        self.assertEqual(self.control.telemetry["deadzone_nm"], expected)
        next_velocity = [value + 0.02 for value in velocity]
        self.update(velocity=next_velocity)
        self.assertTrue(all(value > 0 for value in self.control.acceleration))
        for threshold, policy, speed, acceleration in zip(
            self.control.telemetry["deadzone_nm"], self.profile.policy,
            next_velocity, self.control.acceleration,
        ):
            self.assertAlmostEqual(
                threshold, policy["deadzone_nm"] + policy["velocity_margin"] * abs(speed)
                + policy["acceleration_margin"] * abs(acceleration),
            )
        self.assertEqual(self.control._baseline_floor, [None] * 7)

    def test_missing_or_nonboolean_common_admission_clears_power_and_confirmation(self):
        for admission in (None, {}, {"allowed": True}, {"common_allowed": 1}, {"common_allowed": False}):
            with self.subTest(admission=admission):
                self.run_frames(residual=20)
                self.assertTrue(any(self.control.outputs(False)[0]))
                self.assertFalse(self.update(admission=admission, residual=20))
                self.assertEqual(self.control.outputs(True), ([0] * 7, [False] * 7))
                self.assertEqual(self.control.confirm, [0] * 7)
                self.assertEqual(self.control.snapshot()["state"], "waiting_native_unlock")
                self.assertEqual(self.control.snapshot()["warmup_s"], 0)
                for _ in range(10):
                    self.update(residual=20)
                    self.assertEqual(self.control.outputs(False)[0], [0] * 7)

    def test_common_admission_reason_distinguishes_waiting_native_and_first_follow_command(self):
        for reason, state in (
            ("waiting_native_unlock", "waiting_native_unlock"),
            ("waiting_first_follow_command", "waiting_follow_command"),
        ):
            self.update(admission=dict(common_allowed=False, reason=reason))
            self.assertEqual(self.control.snapshot()["reason"], reason)
            self.assertEqual(self.control.snapshot()["state"], state)

    def test_repeated_stale_gap_and_invalid_frames_clear_output_and_require_fresh_warmup(self):
        self.run_frames(residual=20)
        previous = self.control.previous
        self.assertFalse(self.control.update(
            previous, self.target, self.target, baseline_admission=dict(common_allowed=True),
        ))
        self.assertEqual(self.control.outputs(False)[0], [0] * 7)
        self.assertEqual(self.control.snapshot()["reason"], "feedback_not_new")
        self.assertEqual(self.control.snapshot()["warmup_s"], 0)
        self.run_frames(count=10, residual=20)
        self.assertEqual(self.control.outputs(False)[0], [0] * 7)
        self.run_frames(residual=20)
        old = self.frame(residual=20)
        self.now += 0.2
        self.assertFalse(self.control.update(
            old, self.target, self.target, baseline_admission=dict(common_allowed=True),
        ))
        self.assertEqual(self.control.snapshot()["reason"], "feedback_not_fresh")
        self.assertEqual(self.control.outputs(False)[0], [0] * 7)
        self.run_frames(residual=20)
        self.control.gap()
        self.assertEqual(self.control.outputs(True), ([0] * 7, [False] * 7))
        self.run_frames(count=10, residual=20)
        self.assertEqual(self.control.outputs(False)[0], [0] * 7)
        invalid = list(self.frame())
        invalid[3] = replace(invalid[3], torque=math.nan)
        with self.assertRaisesRegex(RuntimeError, "finite real feedback"):
            self.control.update(invalid, self.target, self.target, baseline_admission=dict(common_allowed=True))
        self.assertEqual(self.control.outputs(False)[0], [0] * 7)

    def test_whole_arm_dynamics_use_real_pose_speed_and_acceleration_and_gripper_is_separate(self):
        self.update(velocity=[0.1] * 6 + [0])
        samples = self.frame(
            velocity=[0.2] * 6 + [0], positions=[0.01, -0.02, 0.03, -0.04, 0.05, -0.06, 0.5],
        )
        with patch.object(self.profile.model, "evaluate", wraps=self.profile.model.evaluate) as model:
            self.control.update(samples, self.target, self.target, baseline_admission=dict(common_allowed=True))
        model.assert_called_once_with(
            [self.profile.to_model(i, sample.q) for i, sample in enumerate(samples[:6])],
            [0.2] * 6, self.control.acceleration[:6],
        )
        self.assertEqual(self.control.telemetry["model_nm"][6], 0)

    def test_per_axis_confirmation_cap_and_rise_rate_remain_independent_and_hold_disabled(self):
        expected = [0, 50, 150, 300, 400, 400, 400]
        self.caps.set(dict(common_mw=400, axis_mw=[0, 50, 150, 300, 450, 1200, 1500]))
        for policy in self.profile.policy:
            policy["rise_mw_s"] = 800
        previous = [0] * 7
        for _ in range(60):
            self.update(residual=20)
            power, holds = self.control.outputs(True)
            self.assertEqual(holds, [False] * 7)
            for value, old, cap in zip(power, previous, expected):
                self.assertLessEqual(value, cap)
                self.assertLessEqual(value - old, 800 * 0.02 + 1e-9)
            previous = power
        self.assertEqual(power, expected)
        self.caps.set(dict(common_mw=400, axis_mw=[0] * 7))
        self.assertEqual(self.control.outputs(True), ([0] * 7, [False] * 7))
        self.update(residual=20)
        self.assertEqual(self.control.power, [0] * 7)

    def test_only_the_axis_with_excess_residual_requests_power(self):
        residual = [0] * 7
        residual[3] = 20
        power, _ = self.run_frames(residual=residual)
        self.assertGreater(power[3], 0)
        self.assertEqual(power[:3] + power[4:], [0] * 6)
        residual[3], residual[6] = 0, 20
        power, _ = self.run_frames(residual=residual)
        self.assertEqual(power[:6], [0] * 6)
        self.assertGreater(power[6], 0)

    def test_model_velocity_and_filtered_acceleration_fail_closed(self):
        self.run_frames(residual=20)
        self.assertFalse(self.update(velocity=[11] + [0] * 6, residual=20))
        self.assertEqual(self.control.outputs(False)[0], [0] * 7)
        self.assertEqual(self.control.snapshot()["state"], "model_invalid")
        self.control.gap()
        self.update()
        self.assertFalse(self.update(dt=0.001, velocity=[5] + [0] * 6, residual=20))
        self.assertEqual(self.control.outputs(False)[0], [0] * 7)
        self.assertEqual(self.control.snapshot()["reason"], "filtered_acceleration_outside_model_range")

    def test_fixed_mode_rejects_local_reference_and_baseline_recapture_without_changing_state(self):
        self.run_frames(residual=20)
        previous = deepcopy(self.control.snapshot())
        for action in (self.control.reset_unloaded_baseline, lambda: self.control.abort_unloaded_baseline("cancel")):
            with self.assertRaisesRegex(ValueError, "do not collect or recapture"):
                action()
            self.assertEqual(self.control.snapshot(), previous)
        self.profile.experimental_damping["local_reference_enabled"] = True
        with self.assertRaisesRegex(ValueError, "cannot use a local"):
            ExperimentalDampingController(self.profile, self.caps)

    def test_invalid_mode_is_rejected_and_omitted_mode_retains_startup_reference(self):
        for invalid in (None, True, [], "fixed_typo"):
            self.profile.experimental_damping["threshold_mode"] = invalid
            with self.assertRaisesRegex(ValueError, "threshold_mode must be"):
                ExperimentalDampingController(self.profile, self.caps)
        del self.profile.experimental_damping["threshold_mode"]
        control = ExperimentalDampingController(self.profile, self.caps)
        self.assertEqual(control.snapshot()["threshold_mode"], "startup_reference")
        self.assertTrue(control.snapshot()["startup_baseline_required"])
        self.assertEqual(control.snapshot()["baseline_ready_axes"], [False] * 7)

    def test_fixed_strategy_requires_confirmed_model_mass_even_with_a_low_experimental_cap(self):
        self.profile.mass_confirmed = False
        self.profile.experimental_damping["max_mw"] = 200
        with self.assertRaisesRegex(ValueError, "Fixed thresholds require confirmed URDF mass coverage"):
            ExperimentalDampingController(self.profile, self.caps)
