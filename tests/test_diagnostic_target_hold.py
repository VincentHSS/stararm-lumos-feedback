"""Offline diagnostic hold checks through the original runtime and send path."""

import math
import time
from types import SimpleNamespace
from unittest.mock import Mock, patch

import test_fixed_threshold_runtime as fixed_fixture
from test_feedback_runtime import FixtureCase

from lerobot_robot_lumos_stararm102.common import limit_target
from lerobot_robot_lumos_stararm102.lumos import Lumos
from stararm_lumos_feedback.runtime import ACTION_KEYS, JOINT_KEYS, DiagnosticHoldError, NativeMotionPaused
from stararm_lumos_feedback.transport import LeaderGap


class DiagnosticTargetHoldTests(FixtureCase):
    make_profile = fixed_fixture.FixedThresholdRuntimeTests.make_profile
    make_session = fixed_fixture.FixedThresholdRuntimeTests.make_session
    feed_button = staticmethod(fixed_fixture.FixedThresholdRuntimeTests.feed_button)

    def ready_session(self, *, completed=True, **options):
        session, robot, button = self.make_session(**options)
        session.caps.set(dict(common_mw=1200, axis_mw=[0] * 7))
        if completed:
            session.step()
        return session, robot, button

    def assert_rejected(self, session, code):
        with self.assertRaises(DiagnosticHoldError) as caught:
            session.request_diagnostic_hold(True)
        self.assertEqual(caught.exception.code, "diagnostic_hold_" + code)
        self.assertEqual(session.diagnostic_hold_status()["state"], "inactive")

    def test_request_only_queues_without_io_or_capture_and_status_is_copied(self):
        session, robot, _ = self.ready_session()
        with (
            patch.object(session.monitor, "snapshot", side_effect=AssertionError("CAN read")),
            patch.object(robot.arm, "get_joint_positions", side_effect=AssertionError("SDK read")),
            patch.object(session.leader, "get_action", side_effect=AssertionError("Leader read")),
            patch.object(session.transport, "observe_native_state", side_effect=AssertionError("UART read")),
            patch.object(robot, "send_action", side_effect=AssertionError("SDK write")),
            patch.object(session.transport, "output", side_effect=AssertionError("UART write")),
        ):
            queued = session.request_diagnostic_hold(True)
            self.assertEqual(queued, dict(state="pending", reason="hold_queued", arm_target_sdk_rad=None))
            queued["state"] = "active"
            self.assertEqual(session.diagnostic_hold_status()["state"], "pending")
        session.step()
        active = session.diagnostic_hold_status()
        active["arm_target_sdk_rad"][0] = 99
        self.assertEqual(session.diagnostic_hold_status()["arm_target_sdk_rad"], [0] * 6)
        for value in (None, 0, 1, "true", [], {}):
            with self.subTest(value=value), self.assertRaises(ValueError):
                session.request_diagnostic_hold(value)

    def test_entry_requires_fixed_engineering_experiment_and_zero_caps(self):
        for field, value in (("mode", "follow"), ("threshold_mode", "startup_reference")):
            session, _, _ = self.ready_session()
            setattr(session, field, value)
            with self.subTest(field=field):
                self.assert_rejected(session, "fixed_experiment_required")
        session, _, _ = self.ready_session()
        session.profile.engineering = False
        self.assert_rejected(session, "fixed_experiment_required")
        session, _, _ = self.ready_session()
        for axis in range(7):
            caps = [0] * 7
            caps[axis] = 1
            session.caps.set(dict(common_mw=1200, axis_mw=caps))
            with self.subTest(axis=axis):
                self.assert_rejected(session, "zero_caps_required")

    def test_entry_rejects_unavailable_session_native_state_and_seed_only(self):
        for field, value in (("_sdk_history_ready", False), ("error", RuntimeError("fault")),
                             ("_startup_rx_error", RuntimeError("RX fault")), ("transport", None),
                             ("reader", None)):
            session, _, _ = self.ready_session()
            setattr(session, field, value)
            with self.subTest(field=field):
                self.assert_rejected(session, "session_unavailable")
        session, _, _ = self.ready_session()
        session.stop.set()
        self.assert_rejected(session, "session_unavailable")
        session, _, _ = self.ready_session()
        session.transport.fault = "transport fault"
        self.assert_rejected(session, "session_unavailable")
        for field in ("manual_hold", "native_output_unknown"):
            session, _, _ = self.ready_session()
            setattr(session.reader if field == "manual_hold" else session.transport, field, True)
            with self.subTest(field=field):
                self.assert_rejected(session, "native_unavailable")
        session, robot, _ = self.ready_session(completed=False)
        robot._previous_target = [0.1] * 6
        session.target = [0.1] * 6 + [0.5]
        self.assert_rejected(session, "complete_follow_required")
        for completed in ([0] * 6, [0] * 6 + [float("nan")], [True] * 7):
            session._baseline_completed_send = completed
            with self.subTest(completed=completed):
                self.assert_rejected(session, "complete_follow_required")

    def test_explicit_no_button_start_remains_eligible_after_complete_send(self):
        session, _, button = self.ready_session(released=False, require_startup_release=False)
        self.assertFalse(button.verified)
        self.assertIsNone(button.locked)
        session.request_diagnostic_hold(True)
        session.step()
        self.assertEqual(session.diagnostic_hold_status()["state"], "active")
        self.assertFalse(button.verified)

    def test_capture_uses_completed_sent_sdk_target_and_keeps_gripper_path(self):
        session, robot, _ = self.ready_session(completed=False)
        session._session_offset_sdk_rad = [0.1] * 6
        session.leader.get_action = lambda: dict(zip(ACTION_KEYS, [0.2] * 6 + [0.5]))
        session.step()
        completed = list(session._baseline_completed_send[:6])
        self.assertEqual(completed, [0.01] * 6)
        self.assertNotEqual(completed, robot.positions)
        session.request_diagnostic_hold(True)
        for arm, grip in ((0.8, 0.8), (-0.5, 0.2)):
            session.leader.get_action = lambda: dict(zip(ACTION_KEYS, [arm] * 6 + [grip]))
            session._gripper_last_stamp -= 0.05
            previous_gripper = robot.sent[-1]["gripper.pos"]
            session.step()
            sent = robot.sent[-1]
            self.assertEqual([sent[key] for key in JOINT_KEYS], completed)
            self.assertEqual(session.desired, completed + [grip])
            self.assertNotEqual(sent["gripper.pos"], previous_gripper)
            self.assertLessEqual(abs(sent["gripper.pos"] - previous_gripper), 0.020000001)
        self.assertEqual(session.diagnostic_hold_status()["arm_target_sdk_rad"], completed)

    def test_observer_model_and_residual_continue_while_held(self):
        session, _, _ = self.ready_session()
        session.request_diagnostic_hold(True)
        with patch.object(session.profile.model, "evaluate", wraps=session.profile.model.evaluate) as evaluate:
            for residual in (0.3, 0.9):
                session.monitor.residual = [residual] * 7
                session.step()
                self.assertTrue(session.controller.telemetry["model_valid"])
                for actual in session.controller.telemetry["residual_nm"]:
                    self.assertAlmostEqual(actual, residual)
            self.assertGreater(evaluate.call_count, 0)
        self.assertEqual(session.experimental_powers([900] * 7), [0] * 7)

    def test_fresh_can_leader_and_sdk_guards_precede_capture(self):
        for guard in ("can", "leader", "sdk"):
            session, robot, _ = self.ready_session()
            session.request_diagnostic_hold(True)
            before = len(robot.sent)
            owner, method = {
                "can": (session.monitor, "snapshot"),
                "leader": (session.leader, "get_action"),
                "sdk": (robot.arm, "get_joint_positions"),
            }[guard]
            error = LeaderGap([0]) if guard == "leader" else RuntimeError(guard + " fault")
            with self.subTest(guard=guard), patch.object(owner, method, side_effect=error):
                with self.assertRaises(type(error)):
                    session.step()
            self.assertEqual(len(robot.sent), before)
            self.assertEqual(session.diagnostic_hold_status()["state"], "pending")
            self.assertIsNone(session.diagnostic_hold_status()["arm_target_sdk_rad"])

    def test_native_lock_pauses_all_sends_and_preserves_active_target(self):
        session, robot, button = self.ready_session()
        session.request_diagnostic_hold(True)
        session.step()
        target = session.diagnostic_hold_status()["arm_target_sdk_rad"]
        sent_count = len(robot.sent)
        self.feed_button(button, 0x11)
        session.reader._command_button_state()
        session.step()
        self.assertEqual(len(robot.sent), sent_count)
        self.assertEqual(session.diagnostic_hold_status()["arm_target_sdk_rad"], target)
        session.leader.get_action = lambda: dict(zip(ACTION_KEYS, [0.9] * 6 + [0.9]))
        self.feed_button(button, 0x10)
        session.reader._command_button_state()
        session.step()
        self.assertEqual(len(robot.sent), sent_count + 1)
        self.assertEqual([robot.sent[-1][key] for key in JOINT_KEYS], target)

    def test_pending_native_pause_cannot_recreate_eligibility_by_live_send(self):
        session, robot, button = self.ready_session()
        session.request_diagnostic_hold(True)
        before = len(robot.sent)
        self.feed_button(button, 0x11)
        session.reader._command_button_state()
        session.step()
        self.assertEqual(session.diagnostic_hold_status()["state"], "pending")
        self.assertEqual(len(robot.sent), before)
        self.assertIsNone(session._baseline_completed_send)
        self.feed_button(button, 0x10)
        session.reader._command_button_state()
        with self.assertRaisesRegex(DiagnosticHoldError, "complete_follow_required"):
            session.step()
        self.assertEqual(len(robot.sent), before)

    def test_pending_active_release_pending_all_zero_output_even_after_cap_change(self):
        for state in ("pending", "active", "release_pending"):
            session, _, _ = self.ready_session()
            session.request_diagnostic_hold(True)
            if state != "pending":
                session.step()
            if state == "release_pending":
                session.request_diagnostic_hold(False)
            session.caps.set(dict(common_mw=1200, axis_mw=[1200] * 7))
            with self.subTest(state=state):
                self.assertEqual(session.experimental_powers([900] * 7), [0] * 7)
                with self.assertRaisesRegex(DiagnosticHoldError, "zero_caps_required"):
                    session.step()

    def test_cap_change_fails_before_next_send_and_late_change_zeros_output(self):
        session, robot, _ = self.ready_session()
        session.request_diagnostic_hold(True)
        before = len(robot.sent)
        original = robot.send_action

        def send_then_change(action):
            sent = original(action)
            session.caps.set(dict(common_mw=1200, axis_mw=[1200] * 7))
            return sent

        with (
            patch.object(robot, "send_action", side_effect=send_then_change),
            patch.object(session.controller, "outputs", return_value=([900] * 7, [False] * 7)),
            patch.object(session.transport, "output", wraps=session.transport.output) as output,
        ):
            session.step()
        self.assertEqual(len(robot.sent), before + 1)
        output.assert_called_once_with([0] * 7, [False] * 7)
        with self.assertRaisesRegex(DiagnosticHoldError, "zero_caps_required"):
            session.step()
        self.assertEqual(len(robot.sent), before + 1)

    def real_adapter(self, session, fake):
        robot = Lumos.__new__(Lumos)
        robot.config = SimpleNamespace(gripper=True, execute=True, max_speed_deg_per_sec=100,
                                       max_target_step_deg=2)
        robot.cameras = {}
        robot.arm = fake.arm
        robot.arm.set_joint_raw = Mock(return_value=True)
        robot.arm.setGripperPosition = Mock(return_value=True)
        robot.limits = session.profile.limits
        robot._previous_target = [0] * 6
        robot._last_send = time.monotonic() - 1
        robot.last_sent_action = robot.last_action_diagnostics = None
        robot._gripper_follow_control = None
        robot.before_control_write = session.check_motion_write
        session.robot = robot
        return robot

    def test_release_uses_real_adapter_limiter_without_resetting_origin_or_time(self):
        session, fake, _ = self.ready_session(completed=False)
        robot = self.real_adapter(session, fake)
        session.leader.get_action = lambda: dict(zip(ACTION_KEYS, [0.4] * 6 + [0.5]))
        session.step()
        held = robot._previous_target.copy()
        session.request_diagnostic_hold(True)
        session.step()
        self.assertEqual(robot._previous_target, held)
        session.leader.get_action = lambda: dict(zip(ACTION_KEYS, [-1.0] * 6 + [0.5]))
        previous_stamp = robot._last_send
        session.request_diagnostic_hold(False)
        self.assertEqual(robot._previous_target, held)
        self.assertEqual(robot._last_send, previous_stamp)
        with patch("lerobot_robot_lumos_stararm102.lumos.limit_target", wraps=limit_target) as limiter:
            session.step()
        origin, desired, dt, speed, max_step = limiter.call_args.args
        self.assertEqual(origin, held)
        self.assertEqual(desired, [-1] * 6)
        self.assertGreater(dt, 0)
        self.assertLess(dt, 1)
        self.assertEqual((speed, max_step), (100, 2))
        for previous, current in zip(held, robot._previous_target):
            self.assertLess(current, previous)
            self.assertLessEqual(previous - current, math.radians(2) + 1e-12)
        self.assertEqual(session.diagnostic_hold_status()["state"], "inactive")

    def test_partial_arm_success_gripper_pause_never_counts_as_completed_send(self):
        session, fake, _ = self.ready_session(completed=False)
        robot = self.real_adapter(session, fake)
        robot.before_control_write = Mock(side_effect=[None, NativeMotionPaused])
        session.step()
        robot.arm.set_joint_raw.assert_called_once()
        robot.arm.setGripperPosition.assert_not_called()
        self.assertIsNone(robot.last_sent_action)
        self.assertIsNone(session._baseline_completed_send)
        self.assert_rejected(session, "complete_follow_required")

    def test_nonzero_cap_during_active_run_stops_and_clears_hold(self):
        session, robot, _ = self.ready_session(
            completed=False, released=False, require_startup_release=False,
        )
        original_step = session.step
        completed_steps = []

        def step_and_request():
            original_step()
            completed_steps.append(session.diagnostic_hold_status()["state"])
            if len(completed_steps) == 1:
                session.request_diagnostic_hold(True)
            elif len(completed_steps) == 2:
                session.caps.set(dict(common_mw=1200, axis_mw=[0, 1, 0, 0, 0, 0, 0]))

        with patch.object(session, "step", side_effect=step_and_request), patch.object(session, "start_watchdog"):
            with self.assertRaisesRegex(DiagnosticHoldError, "zero_caps_required"):
                session.run(0.2)
        self.assertEqual(completed_steps, ["inactive", "active"])
        self.assertEqual(len(robot.sent), 2)
        self.assertEqual(session.diagnostic_hold_status()["state"], "inactive")
        self.assertTrue(robot.cleaned)
        self.assertTrue(session.monitor.closed)

    def test_publish_uses_shared_state_key_and_session_finally_clears_ephemeral_hold(self):
        for fault in (False, True):
            session, robot, _ = self.ready_session()
            session.request_diagnostic_hold(True)
            session.step()
            session.dashboard = SimpleNamespace(publish=Mock())
            session.publish("active")
            published = session.dashboard.publish.call_args.kwargs
            self.assertEqual(published["diagnostic_target_hold"]["state"], "active")
            self.assertNotIn("diagnostic_hold", published)
            if fault:
                session.error = RuntimeError("synthetic watchdog fault")
                with self.assertRaisesRegex(RuntimeError, "synthetic watchdog fault"):
                    session.run()
            else:
                session.stop.set()
                session.run()
            with self.subTest(fault=fault):
                self.assertEqual(session.diagnostic_hold_status(), dict(
                    state="inactive", reason="session_stopped", arm_target_sdk_rad=None,
                ))
                self.assertTrue(robot.cleaned)
                self.assertTrue(session.monitor.closed)
