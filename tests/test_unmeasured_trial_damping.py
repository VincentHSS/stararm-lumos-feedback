"""Explicit operator trials never pretend that unmeasured axes are tuned."""

from copy import deepcopy
from unittest.mock import patch

import test_fixed_threshold_damping as fixed_fixture
from test_feedback_runtime import FixtureCase

from stararm_lumos_feedback.control import Caps
from stararm_lumos_feedback.experimental import ExperimentalDampingController


class UnmeasuredTrialDampingTests(FixtureCase):
    frame = fixed_fixture.FixedThresholdDampingTests.frame
    update = fixed_fixture.FixedThresholdDampingTests.update
    run_frames = fixed_fixture.FixedThresholdDampingTests.run_frames

    def setUp(self):
        super().setUp()
        self.profile.engineering = self.profile.mass_confirmed = True
        self.profile.experimental_damping = dict(
            authorized=True, unloaded_confirmed=True, max_mw=None, native_button_required=True,
            threshold_mode="fixed", local_reference_enabled=False,
        )
        self.now, self.sequence = 10.0, 0
        self.caps = Caps()
        self.target = [0.0] * 6 + [0.5]
        self.profile.commissioning = dict(
            fixed_threshold_status="partially_measured",
            fixed_threshold_review=dict(basis="Synthetic reviewed axes only.", axes=[3, 6]),
            experimental_damping=deepcopy(self.profile.experimental_damping),
        )
        self.profile.commissioning["experimental_damping"]["operator_unmeasured_trial"] = dict(
            authorized=True, axes=[1, 2], basis="Synthetic explicit operator request; no tuning claim.",
        )
        self.profile.experimental_damping = self.profile.commissioning["experimental_damping"]
        self.control = ExperimentalDampingController(self.profile, self.caps, clock=lambda: self.now)

    def test_only_bound_trial_and_reviewed_axes_output_for_both_residual_signs(self):
        policy = deepcopy(self.profile.policy)
        for sign in (1, -1):
            with self.subTest(sign=sign):
                self.control = ExperimentalDampingController(self.profile, self.caps, clock=lambda: self.now)
                with patch.object(self.control.baseline, "update") as baseline:
                    power, holds = self.run_frames(residual=sign * 20)
                baseline.assert_not_called()
                self.assertEqual(power, [0, 1200, 1200, 1200, 0, 0, 1200])
                self.assertEqual(holds, [False] * 7)
                state = self.control.snapshot()
                self.assertEqual(state["state"], "unmeasured_trial")
                self.assertEqual(state["reason"], "operator_unmeasured_trial")
                self.assertFalse(state["fixed_threshold_ready"])
                self.assertEqual(state["fixed_threshold_ready_axes"], [False, False, False, True, False, False, True])
                self.assertEqual(state["fixed_threshold_trial_axes"], [False, True, True, False, False, False, False])
                self.assertEqual(state["fixed_threshold_output_axes"], [False, True, True, True, False, False, True])
                self.assertEqual(state["baseline_ready_axes"], state["fixed_threshold_ready_axes"])
                self.assertEqual(self.profile.policy, policy)

    def test_snapshot_and_profile_mutations_cannot_expand_initialized_trial_permission(self):
        self.run_frames(residual=20)
        snapshot = self.control.snapshot()
        snapshot["fixed_threshold_trial_axes"][:] = [True] * 7
        snapshot["fixed_threshold_output_axes"][:] = [True] * 7
        self.profile.experimental_damping["operator_unmeasured_trial"]["axes"][:] = [0, 1, 2, 4, 5]
        self.assertEqual(self.control._output_axes(), [False, True, True, True, False, False, True])
        self.assertFalse(self.control.fixed_threshold_ready)

    def test_final_boundary_clears_all_other_axes_and_keeps_trial_readiness_false(self):
        self.run_frames(residual=20)
        self.control.power = [900] * 7
        self.control.confirm = [2] * 7
        self.control.active = [True] * 7
        power, holds = self.control.outputs(True)
        self.assertEqual(power, [0, 900, 900, 900, 0, 0, 900])
        self.assertEqual(holds, [False] * 7)
        self.assertEqual(self.control.confirm, [0, 2, 2, 2, 0, 0, 2])
        self.assertFalse(self.control.snapshot()["fixed_threshold_ready_axes"][2])

    def test_trial_does_not_skip_new_frame_warmup_or_confirmation(self):
        for _ in range(13):
            self.update(residual=20)
            self.assertEqual(self.control.outputs(False)[0], [0] * 7)
        self.assertEqual(self.control.snapshot()["state"], "warming_up")
        self.run_frames(count=20, residual=20)
        self.assertGreater(self.control.outputs(False)[0][2], 0)

    def test_trial_keeps_zero_caps_zero_and_uses_existing_power_slew(self):
        self.run_frames(residual=0)
        self.caps.set(dict(common_mw=1200, axis_mw=[1200, 0, 1200, 1200, 1200, 1200, 1200]))
        previous = 0
        for _ in range(30):
            self.update(residual=20)
            power = self.control.outputs(False)[0]
            self.assertEqual(power[1], 0)
            self.assertLessEqual(power[2] - previous, self.control.effective_rise_rates()[2] * .02 + 1e-7)
            previous = power[2]
        self.assertGreater(previous, 0)

    def test_trial_keeps_coupled_model_and_native_admission_guards(self):
        self.run_frames(residual=20)
        with patch.object(self.profile.model, "evaluate", wraps=self.profile.model.evaluate) as model:
            self.update(residual=20, velocity=[.2] * 6 + [0])
        self.assertEqual(len(model.call_args.args[0]), 6)
        self.assertFalse(self.update(velocity=[11] + [0] * 6, residual=20))
        self.assertEqual(self.control.outputs(False)[0], [0] * 7)
        self.assertEqual(self.control.snapshot()["state"], "model_invalid")
        self.run_frames(residual=20)
        self.assertFalse(self.update(admission=dict(common_allowed=False), residual=20))
        self.assertEqual(self.control.outputs(False)[0], [0] * 7)
        self.assertEqual(self.control.snapshot()["state"], "waiting_native_unlock")

    def test_trial_release_uses_existing_residual_filter_confirmation_and_fall_limit(self):
        self.run_frames(residual=20)
        self.run_frames(count=150, residual=0)
        self.assertEqual(self.control.outputs(False)[0], [0] * 7)
        self.assertEqual(self.control.snapshot()["state"], "unmeasured_trial")
