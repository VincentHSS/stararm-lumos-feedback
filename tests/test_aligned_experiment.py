"""Offline integration of aligned dynamics with the existing experiment gates."""

import json
import math
from copy import deepcopy
from types import SimpleNamespace
from unittest.mock import Mock, patch

import test_fixed_threshold_runtime as fixed_support
from test_feedback_runtime import FixtureCase

from stararm_lumos_feedback.config import Profile
from stararm_lumos_feedback.control import Caps
from stararm_lumos_feedback.experimental import ExperimentalDampingController
from stararm_lumos_feedback.transport import Sample


class AlignedExperimentTests(FixtureCase):
    def make_profile(self, mode="fixed", **options):
        options.setdefault("dynamics_observer", "aligned_rnea")
        return fixed_support.FixedThresholdRuntimeTests.make_profile(self, mode, **options)

    def make_session(self, *, released=True):
        return fixed_support.FixedThresholdRuntimeTests.make_session(self, released=released)

    feed_button = staticmethod(fixed_support.FixedThresholdRuntimeTests.feed_button)

    def test_opt_in_changes_binding_without_touching_calibration_or_legacy_default(self):
        legacy = self.make_profile(dynamics_observer="filtered_acceleration")
        previous = legacy.binding()
        calibration = (self.root / "calibration.json").read_bytes()
        binding = self.root / "comparison.binding.json"
        binding.write_text(json.dumps(previous))
        aligned = self.make_profile()
        self.assertNotEqual(previous, aligned.binding())
        with self.assertRaisesRegex(ValueError, "regenerate"):
            aligned.verify(binding)
        binding.write_text(json.dumps(aligned.binding()))
        aligned.verify(binding)
        self.assertEqual((self.root / "calibration.json").read_bytes(), calibration)
        self.assertIsNotNone(ExperimentalDampingController(aligned, Caps()).aligned_dynamics)
        self.assertIsNone(ExperimentalDampingController(legacy, Caps()).aligned_dynamics)
        data = deepcopy(aligned.data)
        del data["commissioning"]["experimental_damping"]["dynamics_observer"]
        aligned.path.write_text(json.dumps(data))
        default = Profile(aligned.path, purpose="experiment")
        self.assertIsNone(ExperimentalDampingController(default, Caps()).aligned_dynamics)

    def test_invalid_observer_and_legacy_reference_combinations_are_rejected(self):
        for value in (None, True, 0, [], {}, "", "other"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                self.make_profile(dynamics_observer=value)
        with self.assertRaises(ValueError):
            self.make_profile(mode="startup_reference")
        with self.assertRaises(ValueError):
            self.make_profile(local_reference_enabled=True)

    def test_impossible_alignment_window_is_rejected_during_offline_profile_loading(self):
        profile = self.make_profile()
        data = deepcopy(profile.data)
        data["axes"][0]["max_age_s"] = 2 / profile.session["fps"]
        profile.path.write_text(json.dumps(data))
        with self.assertRaisesRegex(ValueError, "two-sided window"):
            Profile(profile.path, purpose="experiment")

    def rig(self):
        self.aligned_profile = self.make_profile()
        self.now = 10.0
        self.step_number = 0
        self.histories = [[] for _ in range(6)]
        self.source_numbers = [0] * 6
        self.control = ExperimentalDampingController(self.aligned_profile, Caps(), clock=lambda: self.now)

    @staticmethod
    def analytic_state(t):
        omega = 2 * math.pi * 0.4
        amplitudes = [0.01, 0.04, 0.035, 0.02, 0.01, 0.01]
        q = [0.1 + value * math.sin(omega * t + i * 0.2) for i, value in enumerate(amplitudes)]
        velocity = [value * omega * math.cos(omega * t + i * 0.2) for i, value in enumerate(amplitudes)]
        acceleration = [-value * omega**2 * math.sin(omega * t + i * 0.2)
                        for i, value in enumerate(amplitudes)]
        return q, velocity, acceleration

    def frame(self, *, load=0.0, gripper_load=0.0, advance=0.01):
        """Six staggered 400 Hz sources observing one coupled analytic motion."""
        self.now += advance
        self.step_number += 1
        for i in range(6):
            while True:
                number = self.source_numbers[i] + 1
                t = number * 0.0025 + i * 0.0003
                if 10 + t > self.now:
                    break
                q, velocity, acceleration = self.analytic_state(t)
                torque = self.aligned_profile.model.evaluate(q, velocity, acceleration)
                torque[3] += load
                self.histories[i].append(Sample(q[i], velocity[i], torque[i], 30, 10 + t,
                                                number, kernel_timestamp=1000 + t))
                self.source_numbers[i] = number
            self.histories[i] = [s for s in self.histories[i] if self.now - s.stamp <= 0.12]
        latest = [history[-1] for history in self.histories]
        latest.append(Sample(0.5, 0, gripper_load, 30, self.now, self.step_number,
                             -0.7014613048553252, 0, 1000 + self.now - 10))
        return tuple(latest), tuple(tuple(history) for history in self.histories)

    def update(self, *, admission=True, history=True, **options):
        samples, histories = self.frame(**options)
        target = [sample.q for sample in samples]
        result = self.control.update(
            samples, target, target,
            baseline_admission={"common_allowed": admission},
            arm_history=histories if history else None,
        )
        return result, samples, histories

    def settle(self, count=90, **options):
        result = None
        for _ in range(count):
            result = self.update(**options)
        return result

    def test_asynchronous_coupled_unloaded_motion_uses_one_model_time(self):
        self.rig()
        self.settle()
        telemetry = self.control.telemetry
        self.assertTrue(telemetry["model_valid"])
        self.assertEqual(self.control.snapshot()["state"], "active")
        self.assertLess(max(abs(x) for x in telemetry["filtered_residual_nm"][:6]), 0.03)
        self.assertEqual(self.control.outputs(False), ([0] * 7, [False] * 7))
        self.assertIn("aligned_dynamics", telemetry)
        for measured, model, residual in zip(
            telemetry["measured_nm"][:6], telemetry["model_nm"][:6], telemetry["residual_nm"][:6],
        ):
            self.assertAlmostEqual(measured - model, residual, places=10)

    def test_external_load_remains_axis_specific_and_is_not_learned_away(self):
        self.rig()
        self.settle(load=2.0)
        power, holds = self.control.outputs(False)
        self.assertGreater(power[3], 0)
        self.assertEqual([value for i, value in enumerate(power) if i != 3], [0] * 6)
        self.assertEqual(holds, [False] * 7)
        self.assertAlmostEqual(self.control.telemetry["filtered_residual_nm"][3], 2, delta=0.03)
        self.assertEqual(self.control.baseline.snapshot()["sample_count"], 0)

    def test_gripper_still_uses_current_motor_torque_independently(self):
        self.rig()
        _, samples, _ = self.settle(gripper_load=1.5)
        telemetry = self.control.telemetry
        self.assertEqual(telemetry["measured_nm"][6], samples[6].torque)
        self.assertEqual(telemetry["model_nm"][6], 0)
        self.assertEqual(telemetry["residual_nm"][6], 1.5)
        self.assertEqual(self.control.outputs(False)[0][:6], [0] * 6)
        self.assertGreater(self.control.outputs(False)[0][6], 0)

    def test_confirmation_uses_model_elapsed_time_without_extra_wall_credit(self):
        self.rig()
        self.settle(load=2.0)
        aligned = deepcopy(self.control.telemetry["aligned_dynamics"])
        aligned["dt_s"] = 0.003
        self.control.confirm = [0.0] * 7
        self.control.active = [False] * 7
        self.control.power = [0.0] * 7
        with patch.object(self.control.aligned_dynamics, "update", return_value=aligned):
            self.update(load=2.0)
        self.assertAlmostEqual(self.control.confirm[3], 0.003)
        self.assertEqual(self.control.outputs(False)[0][3], 0)

    def test_historical_catchup_cannot_increase_physical_rise_or_fall_step(self):
        self.rig()
        self.settle(load=2.0)
        aligned = deepcopy(self.control.telemetry["aligned_dynamics"])
        aligned["dt_s"] = 0.04
        self.control.power = [0.0] * 7
        previous = self.control.previous
        with patch.object(self.control.aligned_dynamics, "update", return_value=aligned):
            _, samples, _ = self.update(load=2.0)
        real_dt = min(s.stamp - old.stamp for s, old in zip(samples, previous))
        self.assertAlmostEqual(
            self.control.outputs(False)[0][3], self.control.effective_rise_rates()[3] * real_dt,
        )
        self.control.power[3] = 800
        self.control.filtered[3] = 0
        aligned["measured_nm"] = list(aligned["model_nm"])
        previous = self.control.previous
        with patch.object(self.control.aligned_dynamics, "update", return_value=aligned):
            _, samples, _ = self.update()
        real_dt = min(s.stamp - old.stamp for s, old in zip(samples, previous))
        self.assertAlmostEqual(
            self.control.outputs(False)[0][3], 800 - self.aligned_profile.policy[3]["fall_mw_s"] * real_dt,
        )

    def test_missing_history_clears_output_and_requires_new_warmup(self):
        self.rig()
        self.settle(load=2.0)
        self.assertGreater(self.control.outputs(False)[0][3], 0)
        result, _, _ = self.update(load=2.0, history=False)
        self.assertFalse(result)
        self.assertFalse(self.control.telemetry["model_valid"])
        self.assertEqual(self.control.outputs(False)[0], [0] * 7)
        self.assertEqual(self.control.confirm, [0] * 7)
        self.assertEqual(self.control.filtered, [0] * 7)
        self.settle(count=10, load=2.0)
        self.assertEqual(self.control.outputs(False)[0], [0] * 7)

    def test_repeated_old_history_cannot_gain_freshness_from_new_raw_samples(self):
        self.rig()
        _, _, old_history = self.settle(load=2.0)
        self.assertGreater(self.control.outputs(False)[0][3], 0)
        samples, _ = self.frame(load=2.0)
        target = [sample.q for sample in samples]
        self.assertFalse(self.control.update(
            samples, target, target, baseline_admission={"common_allowed": True}, arm_history=old_history,
        ))
        self.assertEqual(self.control.outputs(False)[0], [0] * 7)
        self.assertEqual(self.control.confirm, [0] * 7)

    def test_nonfinite_filter_failures_clear_old_aligned_model_and_output(self):
        for field in ("_guard_acceleration", "filtered"):
            with self.subTest(field=field):
                self.rig()
                self.settle(load=2.0)
                self.assertGreater(self.control.outputs(False)[0][3], 0)
                getattr(self.control, field)[3] = math.nan
                with self.assertRaisesRegex(RuntimeError, "Non-finite experimental"):
                    self.update(load=2.0)
                self.assertEqual(self.control.outputs(False)[0], [0] * 7)
                self.assertEqual(self.control.confirm, [0] * 7)
                self.assertFalse(self.control.telemetry["model_valid"])
                self.assertFalse(self.control.telemetry["aligned_dynamics"]["valid"])
                for name in ("model_nm", "residual_nm", "filtered_residual_nm"):
                    self.assertEqual(self.control.telemetry[name], [None] * 7)
                self.assertIsNone(self.control.aligned_dynamics._time)

    def test_native_admission_gap_and_inhibit_cannot_reuse_old_confirmation(self):
        for reset in ("admission", "gap", "inhibit"):
            with self.subTest(reset=reset):
                self.rig()
                self.settle(load=2.0)
                self.assertGreater(self.control.outputs(False)[0][3], 0)
                if reset == "admission":
                    self.update(admission=False, load=2.0)
                elif reset == "gap":
                    self.control.gap()
                else:
                    self.control.inhibit("native_button_unknown_locked_or_incomplete")
                self.assertEqual(self.control.outputs(False)[0], [0] * 7)
                self.assertEqual(self.control.confirm, [0] * 7)
                self.assertFalse(self.control.telemetry["model_valid"])
                self.assertFalse(self.control.telemetry["aligned_dynamics"]["valid"])
                for field in ("model_nm", "residual_nm", "filtered_residual_nm"):
                    self.assertEqual(self.control.telemetry[field], [None] * 7)
                self.settle(count=10, load=2.0)
                self.assertEqual(self.control.outputs(False)[0], [0] * 7)

    def test_runtime_passes_history_only_to_selected_observer(self):
        session, robot, _ = self.make_session()
        session._baseline_completed_send = [0] * 6 + [0.5]
        history = ((),) * 6
        session.monitor.recent_arm_history = Mock(return_value=history)
        with patch.object(session.controller, "update", return_value=False) as update:
            session.step()
        self.assertTrue(robot.sent)
        session.monitor.recent_arm_history.assert_called_once()
        self.assertTrue(math.isfinite(session.monitor.recent_arm_history.call_args.kwargs["ended_at"]))
        self.assertIs(update.call_args.kwargs["arm_history"], history)
        self.assertTrue(update.call_args.kwargs["baseline_admission"]["common_allowed"])
        self.assertEqual(session.transport.command_button.locked, False)
        legacy = self.make_profile(dynamics_observer="filtered_acceleration")
        with patch.object(self, "make_profile", return_value=legacy):
            session, _, _ = self.make_session()
        session._baseline_completed_send = [0] * 6 + [0.5]
        session.monitor.recent_arm_history = Mock(side_effect=AssertionError("legacy requested new observer history"))
        with patch.object(session.controller, "update", return_value=False) as update:
            session.step()
        session.monitor.recent_arm_history.assert_not_called()
        self.assertIsNone(update.call_args.kwargs.get("arm_history"))

    def test_incomplete_native_release_still_blocks_motion_and_damping(self):
        session, robot, button = self.make_session(released=False)
        self.feed_button(button, 0x10, range(5))
        session._baseline_completed_send = [0] * 6 + [0.5]
        session.controller.power = [200] * 7
        session.controller.confirm = [1] * 7
        session.monitor.recent_arm_history = Mock(return_value=((),) * 6)
        session.step()
        self.assertEqual(robot.sent, [])
        self.assertEqual(session.controller.outputs(False)[0], [0] * 7)
        self.assertIsNone(session._baseline_completed_send)

    def test_native_lock_after_model_evaluation_still_revokes_motion_and_output(self):
        session, robot, button = self.make_session()
        session._baseline_completed_send = [0] * 6 + [0.5]
        session.monitor.recent_arm_history = Mock(return_value=((),) * 6)

        def evaluate_then_lock(*args, **kwargs):
            session.controller.power = [200] * 7
            session.controller.confirm = [1] * 7
            self.feed_button(button, 0x11)
            return True

        with patch.object(session.controller, "update", side_effect=evaluate_then_lock):
            session.step()
        self.assertEqual(robot.sent, [])
        self.assertEqual(session.controller.outputs(False)[0], [0] * 7)
        self.assertIsNone(session._baseline_completed_send)
        self.assertTrue(session.reader.manual_hold)

    def test_runtime_without_history_method_keeps_following_but_no_model_or_power(self):
        session, robot, _ = self.make_session()
        session._baseline_completed_send = [0] * 6 + [0.5]
        self.assertFalse(hasattr(session.monitor, "recent_arm_history"))
        for _ in range(3):
            session.step()
        self.assertTrue(robot.sent)
        self.assertFalse(session.controller.telemetry["model_valid"])
        self.assertEqual(session.controller.outputs(False)[0], [0] * 7)

    def test_current_raw_can_fault_still_stops_before_history_or_motion(self):
        session, robot, _ = self.make_session()
        session.monitor.recent_arm_history = Mock(return_value=((),) * 6)
        session.monitor.error = RuntimeError("synthetic raw CAN stale")
        with self.assertRaisesRegex(RuntimeError, "raw CAN stale"):
            session.step()
        self.assertEqual(robot.sent, [])
        session.monitor.recent_arm_history.assert_not_called()

    def test_sdk_coordinate_mismatch_still_stops_before_history_or_motion(self):
        session, robot, _ = self.make_session()
        session.monitor.recent_arm_history = Mock(return_value=((),) * 6)
        with patch.object(session, "check_sdk", side_effect=RuntimeError("synthetic SDK mismatch")):
            with self.assertRaisesRegex(RuntimeError, "SDK mismatch"):
                session.step()
        self.assertEqual(robot.sent, [])
        session.monitor.recent_arm_history.assert_not_called()

    def test_publish_keeps_aligned_torque_tuple_and_latest_display_pose_separate(self):
        session, _, _ = self.make_session()
        session.dashboard = SimpleNamespace(publish=Mock())
        samples = session.monitor.snapshot()
        measured = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 0.0]
        model = [0.1] * 6 + [0.0]
        residual = [value - theory for value, theory in zip(measured, model)]
        session.controller.telemetry = dict(
            model_valid=True, measured_nm=measured, model_nm=model, residual_nm=residual,
            q_urdf=[0.1] * 6, aligned_dynamics={"valid": True, "q_urdf": [0.1] * 6},
        )
        session.publish("active", samples)
        published = session.dashboard.publish.call_args.kwargs
        self.assertEqual(published["measured_nm"], measured)
        self.assertEqual(published["current_measured_nm"], [s.torque for s in samples])
        self.assertEqual(published["q_sdk"], [s.q for s in samples])
        self.assertEqual(published["q_urdf"], [session.profile.to_model(i, s.q)
                                             for i, s in enumerate(samples[:6])])
        self.assertEqual(published["aligned_dynamics"]["q_urdf"], [0.1] * 6)
        self.assertEqual(published["residual_nm"], residual)
        self.assertEqual(published["pose"], session.controller.pose([s.q for s in samples[:6]]))
