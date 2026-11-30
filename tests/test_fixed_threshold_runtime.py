"""Fixed policy admission uses real native state and completed software sends.

All frames, adapters and SDK resources here are synthetic and remain offline.
"""

import http.client
import json
import math
import struct
from copy import deepcopy
from types import SimpleNamespace
from unittest.mock import Mock, patch

from test_feedback_runtime import UART, FakeLeader, FakeRobot, FixtureCase, LiveMonitor

from lerobot_robot_lumos_stararm102.button_protocol import CommandButtonState
from stararm_lumos_feedback.config import Profile
from stararm_lumos_feedback.connection import InspectionConnection
from stararm_lumos_feedback.control import Caps
from stararm_lumos_feedback.dashboard import Dashboard
from stararm_lumos_feedback.runtime import ACTION_KEYS, BaselineRecaptureError, LeaderReader, Session
from stararm_lumos_feedback.transport import Fashionstar, packet


class FixedThresholdRuntimeTests(FixtureCase):
    def make_profile(self, mode="fixed", **options):
        data = deepcopy(self.profile.data)
        contract = dict(
            authorized=True, unloaded_confirmed=True, max_mw=None, native_button_required=True,
        )
        if mode is not None:
            contract["threshold_mode"] = mode
        contract.update(options)
        data.update(version=3, commissioning=dict(
            status="engineering_initial", force_authorized=False, mass_coverage_inferred=False,
            allowed_modes=["inspect", "follow", "monitor", "experiment"], experimental_damping=contract,
            fixed_threshold_status="measured",
            fixed_threshold_review=dict(basis="Synthetic test fixture only; no hardware tuning claim."),
        ))
        self.profile.path.write_text(json.dumps(data))
        return Profile(self.profile.path, purpose="experiment")

    def make_session(self, *, released=True, mode="fixed", require_startup_release=True):
        profile = self.make_profile(mode, native_button_startup_required=require_startup_release)
        uart, robot = UART(), FakeRobot()
        robot.config = SimpleNamespace(max_target_step_deg=2)
        robot.limits = profile.limits
        leader = FakeLeader(uart)
        leader.get_action = lambda: dict(zip(ACTION_KEYS, [0] * 6 + [0.5]))
        button = CommandButtonState(require_startup_release=require_startup_release)
        if released:
            self.feed_button(button, 0x10)
        session = Session(profile, robot, leader, Caps(), mode="experiment", monitor=LiveMonitor(profile))
        session.transport = Fashionstar(
            uart, range(7), enabled=True, timeout=0.03, command_button=button,
            protect_native_hold=True, max_output_mw=1500, allow_hold=False,
        )
        session.reader = LeaderReader(leader, session.transport)
        session._sdk_history_ready = True
        session.desired = [0] * 6 + [0.5]
        return session, robot, button

    @staticmethod
    def feed_button(button, mode, ids=range(6)):
        button.feed(b"".join(packet(24, struct.pack("<BBH", i, mode, 0)) for i in ids))

    def test_default_remains_startup_reference_and_modes_change_normal_binding(self):
        profile = self.make_profile(None)
        self.assertNotIn("threshold_mode", profile.experimental_damping)
        old_binding = profile.binding()
        path = self.root / "old.binding.json"
        path.write_text(json.dumps(old_binding))
        profile.verify(path)
        calibration = (self.root / "calibration.json").read_bytes()
        sdk = (self.root / "sdk/src/libstartouch.so").read_bytes()
        fixed = self.make_profile()
        self.assertNotEqual(old_binding, fixed.binding())
        with self.assertRaisesRegex(ValueError, "regenerate"):
            fixed.verify(path)
        path.write_text(json.dumps(fixed.binding()))
        fixed.verify(path)
        self.assertEqual((self.root / "calibration.json").read_bytes(), calibration)
        self.assertEqual((self.root / "sdk/src/libstartouch.so").read_bytes(), sdk)
        with self.assertRaisesRegex(ValueError, "cannot enable force"):
            Profile(fixed.path, purpose="run")

    def test_invalid_mode_conflicting_reference_and_missing_mass_are_rejected(self):
        for value in (None, "", "other", True, 0, [], {}):
            with self.subTest(value=value), self.assertRaises(ValueError):
                self.make_profile(threshold_mode=value)
        with self.assertRaisesRegex(ValueError, "local residual reference"):
            self.make_profile(local_reference_enabled=True)
        for value in (True, 1, "true"):
            with self.subTest(reference=value), self.assertRaises(ValueError):
                self.make_profile(local_reference_enabled=value)
        fixed = self.make_profile(local_reference_enabled=False)
        data = deepcopy(fixed.data)
        data["mass_coverage"] = "UNCONFIRMED"
        data["commissioning"]["experimental_damping"]["max_mw"] = 200
        fixed.path.write_text(json.dumps(data))
        with self.assertRaisesRegex(ValueError, "confirmed model mass coverage"):
            Profile(fixed.path, purpose="experiment")

    def test_fixed_does_not_relax_existing_explicit_authorization_contract(self):
        for key in ("authorized", "unloaded_confirmed", "native_button_required"):
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, "explicit authorization"):
                self.make_profile(**{key: False})

    def test_direct_start_is_explicit_boolean_fixed_only_and_changes_binding(self):
        strict = self.make_profile()
        strict_binding = strict.binding()
        direct = self.make_profile(native_button_startup_required=False)
        self.assertNotEqual(strict_binding, direct.binding())
        self.assertFalse(InspectionConnection(
            direct, self.root / "unused.binding.json", SimpleNamespace(publish=lambda **state: None),
        ).status()["native_button_startup_required"])
        for value in (None, 0, 1, "false", []):
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, "must be a boolean"):
                self.make_profile(native_button_startup_required=value)
        with self.assertRaisesRegex(ValueError, "requires fixed"):
            self.make_profile("startup_reference", native_button_startup_required=False)

    def test_direct_start_needs_first_send_but_no_fabricated_button_release(self):
        session, robot, button = self.make_session(released=False, require_startup_release=False)
        self.assertFalse(button.verified)
        self.assertIsNone(button.locked)
        self.assertFalse(session.reader.manual_hold)
        self.assertEqual(
            session.initial_baseline_admission(session.monitor.snapshot())["reason"],
            "waiting_first_follow_command",
        )
        session.step()
        self.assertTrue(robot.sent)
        self.assertTrue(session.initial_baseline_admission(session.monitor.snapshot())["allowed"])
        self.assertFalse(button.verified)
        # A real lock revokes both following and all six software mode writes.
        self.feed_button(button, 0x11)
        previous_targets = len(robot.sent)
        previous_writes = len(session.transport.uart.writes)
        session.step()
        self.assertEqual(len(robot.sent), previous_targets)
        self.assertTrue(session.reader.manual_hold)
        arm_writes = [frame for frame in session.transport.uart.writes[previous_writes:]
                      if frame[2] == 24 and frame[4] in range(6)]
        self.assertEqual(arm_writes, [])
        self.feed_button(button, 0x10)
        session.step()
        self.assertGreater(len(robot.sent), previous_targets)

    def test_direct_start_partial_native_event_never_resumes_as_unknown(self):
        session, robot, button = self.make_session(released=False, require_startup_release=False)
        session.step()
        self.feed_button(button, 0x11, [0])
        previous_targets = len(robot.sent)
        session.step()
        self.assertEqual(len(robot.sent), previous_targets)
        self.assertTrue(session.reader.manual_hold)
        self.assertFalse(session.initial_baseline_admission(session.monitor.snapshot())["allowed"])
        self.feed_button(button, 0x10)
        session.step()
        self.assertGreater(len(robot.sent), previous_targets)

    def test_fixed_threshold_status_is_explicit_bound_and_requires_its_own_review(self):
        profile = self.make_profile()
        measured_binding = profile.binding()
        for status in (None, "not_measured"):
            data = deepcopy(profile.data)
            data["commissioning"].pop("fixed_threshold_review")
            if status is None:
                data["commissioning"].pop("fixed_threshold_status")
            else:
                data["commissioning"]["fixed_threshold_status"] = status
            profile.path.write_text(json.dumps(data))
            unmeasured = Profile(profile.path, purpose="experiment")
            self.assertEqual(unmeasured.fixed_threshold_status, "not_measured")
            self.assertNotEqual(unmeasured.binding(), measured_binding)
        for status in (True, 1, None, "", "yes", "reviewed", "measured_unverified", [], {}):
            data = deepcopy(profile.data)
            data["commissioning"]["fixed_threshold_status"] = status
            profile.path.write_text(json.dumps(data))
            with self.subTest(status=status), self.assertRaisesRegex(ValueError, "fixed_threshold_status"):
                Profile(profile.path, purpose="experiment")
        for review in (None, {}, {"basis": ""}, {"basis": "   "}, {"basis": True},
                       {"basis": "test", "extra": True}):
            data = deepcopy(profile.data)
            data["commissioning"]["fixed_threshold_review"] = review
            profile.path.write_text(json.dumps(data))
            with self.subTest(review=review), self.assertRaisesRegex(ValueError, "fixed_threshold_review"):
                Profile(profile.path, purpose="experiment")

    def test_unmeasured_fixed_session_keeps_follow_path_and_cannot_write_damping(self):
        session, robot, _ = self.make_session()
        session.profile.commissioning["fixed_threshold_status"] = "not_measured"
        from stararm_lumos_feedback.experimental import ExperimentalDampingController

        session.controller = ExperimentalDampingController(session.profile, session.caps)
        session.baseline = session.controller.baseline
        # Verify the real Session path continues to send targets while the
        # final controller output boundary rejects stale nonzero requests.
        with patch.object(session.controller, "update", return_value=True), \
             patch.object(session.transport, "output", wraps=session.transport.output) as output:
            session.controller.power = [900] * 7
            session.step()
        self.assertTrue(robot.sent)
        self.assertEqual(session._baseline_completed_send, [0] * 6 + [0.5])
        output.assert_called_once_with([0] * 7, [False] * 7)

    def test_partial_fixed_review_has_explicit_subset_and_changes_normal_binding(self):
        profile = self.make_profile()
        measured_binding = profile.binding()
        data = deepcopy(profile.data)
        data["commissioning"].update(
            fixed_threshold_status="partially_measured",
            fixed_threshold_review=dict(basis="Synthetic review only.", axes=[1, 2]),
        )
        profile.path.write_text(json.dumps(data))
        partial = Profile(profile.path, purpose="experiment")
        self.assertEqual(partial.fixed_threshold_status, "partially_measured")
        self.assertEqual(list(partial.fixed_threshold_ready_axes), [False, True, True, False, False, False, False])
        self.assertNotEqual(partial.binding(), measured_binding)
        partial_binding = partial.binding()
        data["commissioning"]["fixed_threshold_review"]["axes"] = [2]
        profile.path.write_text(json.dumps(data))
        self.assertNotEqual(Profile(profile.path, purpose="experiment").binding(), partial_binding)

    def test_partial_fixed_review_rejects_ambiguous_or_malformed_subsets(self):
        profile = self.make_profile()
        for review in (
            None, {}, {"basis": "test"}, {"basis": "", "axes": [1]},
            {"basis": True, "axes": [1]}, {"basis": "test", "axes": [1], "extra": 0},
            *({"basis": "test", "axes": axes} for axes in (
                None, 1, "1", {}, [], list(range(7)), [1, 1], [True], [1.0], ["1"], [-1], [7], [[1]],
            )),
        ):
            data = deepcopy(profile.data)
            data["commissioning"].update(
                fixed_threshold_status="partially_measured", fixed_threshold_review=review,
            )
            profile.path.write_text(json.dumps(data))
            with self.subTest(review=review), self.assertRaisesRegex(ValueError, "fixed_threshold_review"):
                Profile(profile.path, purpose="experiment")
        for status in ("not_measured", "measured"):
            data = deepcopy(profile.data)
            data["commissioning"].update(
                fixed_threshold_status=status,
                fixed_threshold_review=dict(basis="test", axes=[1]),
            )
            profile.path.write_text(json.dumps(data))
            with self.subTest(status=status), self.assertRaisesRegex(ValueError, "fixed_threshold_review"):
                Profile(profile.path, purpose="experiment")

    def test_partially_measured_session_keeps_follow_path_and_only_writes_reviewed_damping(self):
        session, robot, _ = self.make_session()
        session.profile.commissioning.update(
            fixed_threshold_status="partially_measured",
            fixed_threshold_review=dict(basis="Synthetic review only.", axes=[1, 2]),
        )
        from stararm_lumos_feedback.experimental import ExperimentalDampingController

        session.controller = ExperimentalDampingController(session.profile, session.caps)
        session.baseline = session.controller.baseline
        with patch.object(session.controller, "update", return_value=True), \
             patch.object(session.transport, "output", wraps=session.transport.output) as output:
            session.controller.power = [900] * 7
            session.step()
        self.assertTrue(robot.sent)
        self.assertEqual(session._baseline_completed_send, [0] * 6 + [0.5])
        output.assert_called_once_with([0, 900, 900, 0, 0, 0, 0], [False] * 7)

    def test_native_complete_release_and_one_successful_send_remain_necessary(self):
        session, robot, button = self.make_session(released=False)
        session._baseline_completed_send = [0] * 6 + [0.5]
        self.feed_button(button, 0x10, range(5))
        admission = session.initial_baseline_admission(session.monitor.snapshot())
        self.assertFalse(admission["allowed"])
        self.assertFalse(admission["common_allowed"])
        self.assertEqual(admission["reason"], "waiting_native_unlock")
        self.assertIsNone(session._baseline_completed_send)
        self.feed_button(button, 0x10, [5])
        admission = session.initial_baseline_admission(session.monitor.snapshot())
        self.assertFalse(admission["common_allowed"])
        self.assertEqual(admission["reason"], "waiting_first_follow_command")
        with patch.object(robot, "send_action", side_effect=RuntimeError("partial write")):
            with self.assertRaisesRegex(RuntimeError, "partial write"):
                session.step()
        self.assertIsNone(session._baseline_completed_send)
        session.step()
        self.assertTrue(robot.sent)
        self.assertEqual(session._baseline_completed_send, [0] * 6 + [0.5])
        admission = session.initial_baseline_admission(session.monitor.snapshot())
        self.assertTrue(admission["allowed"])
        self.assertTrue(admission["common_allowed"])

    def test_fixed_does_not_wait_for_arm_or_gripper_target_arrival(self):
        session, _, _ = self.make_session()
        session._baseline_completed_send = [0] * 6 + [0.5]
        session._baseline_completed_send[3] = 0.4
        session.desired[2], session.desired[6] = 0.4, 0.9
        before = deepcopy((session.target, session.desired, session._baseline_completed_send))
        admission = session.initial_baseline_admission(session.monitor.snapshot())
        self.assertTrue(admission["allowed"])
        self.assertTrue(admission["common_allowed"])
        self.assertEqual(admission["reason"], "fixed_threshold_admission_allowed")
        self.assertEqual(admission["threshold_mode"], "fixed")
        self.assertIn("J3", admission["target_blocked_axes"])
        self.assertIn("J4", admission["arrival_blocked_axes"])
        self.assertIn("gripper", admission["target_blocked_axes"])
        self.assertTrue(all(group["allowed"] for group in admission["groups"].values()))
        self.assertEqual((session.target, session.desired, session._baseline_completed_send), before)
        session.threshold_mode = "startup_reference"
        legacy = session.initial_baseline_admission(session.monitor.snapshot())
        self.assertFalse(legacy["allowed"])
        self.assertTrue(legacy["common_allowed"])
        self.assertEqual(legacy["reason"], "waiting_follow_target")

    def test_invalid_common_inputs_never_become_fixed_admission(self):
        for invalid in ("samples", "position", "sent", "desired", "limits", "step"):
            session, _, _ = self.make_session()
            samples = list(session.monitor.snapshot())
            session._baseline_completed_send = [0] * 6 + [0.5]
            if invalid == "samples":
                samples.pop()
            elif invalid == "position":
                samples[0] = SimpleNamespace(q=math.nan)
            elif invalid == "sent":
                session._baseline_completed_send[0] = math.nan
            elif invalid == "desired":
                session.desired[0] = False
            elif invalid == "limits":
                session.robot.limits = ([0] * 6, [0] * 6)
            elif invalid == "step":
                session.robot.config.max_target_step_deg = math.nan
            with self.subTest(invalid=invalid):
                admission = session.initial_baseline_admission(samples)
                self.assertFalse(admission["allowed"])
                self.assertFalse(admission["common_allowed"])
                self.assertTrue(all(not group["allowed"] for group in admission["groups"].values()))

    def test_native_relock_revokes_previous_successful_send(self):
        session, _, button = self.make_session()
        session._baseline_completed_send = [0] * 6 + [0.5]
        self.assertTrue(session.initial_baseline_admission(session.monitor.snapshot())["common_allowed"])
        self.feed_button(button, 0x11)
        self.assertFalse(session.initial_baseline_admission(session.monitor.snapshot())["common_allowed"])
        self.assertIsNone(session._baseline_completed_send)
        self.feed_button(button, 0x10)
        self.assertEqual(
            session.initial_baseline_admission(session.monitor.snapshot())["reason"],
            "waiting_first_follow_command",
        )

    def test_absent_unverified_or_unknown_native_state_is_not_a_release(self):
        for invalid in ("absent", "unverified", "unknown"):
            session, _, button = self.make_session()
            session._baseline_completed_send = [0] * 6 + [0.5]
            if invalid == "absent":
                session.transport.command_button = None
            elif invalid == "unverified":
                button.verified = False
            else:
                session.transport.native_output_unknown = True
            # Even an unexpectedly permissive observer cannot stand in for
            # the complete native release used by the actual session.
            with self.subTest(invalid=invalid), patch.object(session.transport, "observe_native_state", return_value=True):
                admission = session.initial_baseline_admission(session.monitor.snapshot())
                self.assertFalse(admission["allowed"])
                self.assertFalse(admission["common_allowed"])
                self.assertIsNone(session._baseline_completed_send)

    def test_fixed_recapture_rejected_in_runtime_and_cached_connection_status(self):
        session, _, _ = self.make_session()
        session.caps.set(dict(common_mw=1200, axis_mw=[0] * 7))
        session.stop.set()
        self.assertEqual(session._baseline_recapture_rejection(), "fixed_threshold_baseline_not_used")
        self.assertFalse(session.can_recapture_baseline())
        with self.assertRaises(BaselineRecaptureError) as error:
            session.request_baseline_recapture()
        self.assertEqual(error.exception.code, "fixed_threshold_baseline_not_used")
        self.assertEqual(session.baseline_recapture_status()["threshold_mode"], "fixed")
        dashboard = SimpleNamespace(snapshot=lambda: {}, publish=Mock())
        connection = InspectionConnection(session.profile, self.root / "unused.binding.json", dashboard)
        connection.mode, connection.state = "experiment", "active"
        connection.worker = SimpleNamespace(is_alive=lambda: True)
        connection.observer = SimpleNamespace(request_baseline_recapture=Mock())
        connection._can_recapture_baseline = True
        status = connection.status()
        self.assertFalse(status["can_recapture_baseline"])
        self.assertEqual(status["threshold_mode"], "fixed")
        with self.assertRaises(BaselineRecaptureError) as error:
            connection.request_baseline_recapture()
        self.assertEqual(error.exception.code, "fixed_threshold_baseline_not_used")
        connection.observer.request_baseline_recapture.assert_not_called()

    def test_fixed_baseline_http_request_returns_stable_conflict_code(self):
        profile = self.make_profile()
        dashboard = Dashboard(Caps(), profile, port=0)
        dashboard.start()
        self.addCleanup(dashboard.close)
        dashboard.connection = InspectionConnection(profile, self.root / "unused.binding.json", dashboard)
        client = http.client.HTTPConnection("127.0.0.1", dashboard.server.server_port, timeout=2)
        self.addCleanup(client.close)
        client.request("POST", "/api/experimental-baseline", json.dumps({"unloaded_confirmed": True}), {
            "Content-Type": "application/json", "X-Feedback-Token": dashboard.token,
        })
        response = client.getresponse()
        self.assertEqual(response.status, 409)
        self.assertEqual(json.loads(response.read())["code"], "fixed_threshold_baseline_not_used")
