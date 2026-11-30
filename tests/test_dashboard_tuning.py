"""Offline dashboard tuning: validate, preserve the hardware contract, and rebind.

Only temporary files and a loopback server on a random port are used. The SDK
resources are inert fixture bytes; no hardware worker is ever started.
"""

import http.client
import io
import json
import math
import tempfile
import unittest
from contextlib import redirect_stdout
from copy import deepcopy
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from test_feedback_runtime import configuration

from stararm_lumos_feedback.cli import prepare
from stararm_lumos_feedback.config import Profile
from stararm_lumos_feedback.connection import InspectionConnection
from stararm_lumos_feedback.control import Caps
from stararm_lumos_feedback.dashboard import Dashboard
from stararm_lumos_feedback.startup import check_startup_pose, current_alignment_reference

TELEOP_KEYS = {
    "max_speed_deg_per_sec", "max_target_step_deg", "filter_min_cutoff_hz",
    "filter_beta", "control_rate_hz", "status_rate_hz", "gripper_max_speed_mm_s",
}
POLICY_KEYS = {
    "deadzone_nm", "velocity_margin", "acceleration_margin", "full_scale_nm",
    "filter_s", "acceleration_filter_s", "confirm_s", "release_s",
    "rise_mw_s", "fall_mw_s",
}


class DashboardTuningTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        original = configuration(self.root)
        # prepare() needs the verified SDK acceleration contract; these values
        # are synthetic and never become physical Lumos settings.
        sdk = self.root / "sdk/src/config/robot_kinematics.yaml"
        sdk.write_text(
            "gripper_control: {type: TypeLJ}\n"
            "pos_vel_mode:\n"
            "  max_acc_limits: [28, 28, 28, 22, 26, 26]\n"
            "  max_dec_limits: [-28, -28, -28, -22, -26, -26]\n",
            encoding="utf-8",
        )
        session = json.loads((self.root / "session.json").read_text())
        session["robot"].update(max_speed_deg_per_sec=100, max_target_step_deg=2)
        session["teleop"].update(filter_min_cutoff_hz=5, filter_beta=0.15)
        session["status_rate_hz"] = 5
        (self.root / "session.json").write_text(json.dumps(session))
        path = self.root / "commissioning.json"
        with redirect_stdout(io.StringIO()):
            prepare(original.path, path)
        self.profile = Profile(path, purpose="inspect")
        self.binding = self.root / "commissioning.binding.json"
        self.binding.write_text(json.dumps(self.profile.binding()))
        self.web = Dashboard(Caps(), self.profile, port=0)
        self.manager = InspectionConnection(self.profile, self.binding, self.web)
        self.web.connection = self.manager
        self.web.start()
        self.addCleanup(self.web.close)
        self.transaction_paths = (
            self.profile.paths["session_file"], self.profile.path, self.binding,
        )

    def request(self, method="GET", path="/api/state", value=None, *, token=True, origin=None, raw=None):
        connection = http.client.HTTPConnection("127.0.0.1", self.web.server.server_port, timeout=3)
        headers = {"Content-Type": "application/json"}
        if token:
            headers["X-Feedback-Token"] = self.web.token
        if origin is not None:
            headers["Origin"] = origin
        body = raw if raw is not None else None if value is None else json.dumps(value)
        try:
            connection.request(method, path, body=body, headers=headers)
            response = connection.getresponse()
            return response.status, json.loads(response.read())
        finally:
            connection.close()

    def current_bytes(self):
        return {path: path.read_bytes() for path in self.transaction_paths}

    def payload(self):
        code, state = self.request()
        self.assertEqual(code, 200)
        tuning = state["tuning"]
        return deepcopy({"teleop": tuning["teleop"], "policy": tuning["policy"]})

    def edited_payload(self):
        value = self.payload()
        value["teleop"].update(
            max_speed_deg_per_sec=35, max_target_step_deg=1.2,
            gripper_max_speed_mm_s=55.5,
            filter_min_cutoff_hz=8, filter_beta=0.3,
            control_rate_hz=75, status_rate_hz=4,
        )
        for index, policy in enumerate(value["policy"]):
            policy.update(
                deadzone_nm=0.15 + index * 0.03, velocity_margin=0.08,
                acceleration_margin=0.02, full_scale_nm=2.5,
                filter_s=0.03, acceleration_filter_s=0.06,
                confirm_s=0.08, release_s=0.09,
                rise_mw_s=4500, fall_mw_s=8000,
            )
        return value

    def enable_fixed_fixture(self):
        """Use the current permission shape, with synthetic offline evidence."""
        data = deepcopy(self.profile.data)
        data["commissioning"].update(
            allowed_modes=["inspect", "follow", "monitor", "experiment"],
            fixed_threshold_status="partially_measured",
            fixed_threshold_review=dict(basis="Synthetic test declaration only", axes=[0, 3, 4, 5, 6]),
            experimental_damping=dict(
                authorized=True, unloaded_confirmed=True, max_mw=None,
                native_button_required=True, native_button_startup_required=False,
                local_reference_enabled=False, threshold_mode="fixed",
                operator_unmeasured_trial=dict(
                    authorized=True, axes=[1, 2], basis="Synthetic test trial only",
                ),
            ),
        )
        self.profile.path.write_text(json.dumps(data))
        self.profile = Profile(self.profile.path, purpose="inspect")
        self.binding.write_text(json.dumps(self.profile.binding()))
        self.manager.profile = self.web.profile = self.profile

    def assert_rejected_without_write(self, value=None, *, expected=400, **options):
        before = self.current_bytes()
        files_before = {path.relative_to(self.root) for path in self.root.rglob("*") if path.is_file()}
        code, result = self.request("POST", "/api/tuning", value, **options)
        self.assertEqual(code, expected, result)
        self.assertEqual(self.current_bytes(), before)
        self.assertEqual(
            {path.relative_to(self.root) for path in self.root.rglob("*") if path.is_file()},
            files_before,
            "A rejected edit left a temporary file or parameter history",
        )

    def test_state_exposes_only_open_fields_and_does_not_enable_hardware(self):
        code, state = self.request()
        self.assertEqual(code, 200)
        tuning = state["tuning"]
        self.assertEqual(
            set(tuning), {
                "editable", "reason", "teleop", "directions", "policy", "teleop_schema", "policy_schema",
            },
        )
        self.assertTrue(tuning["editable"])
        self.assertEqual(set(tuning["teleop"]), TELEOP_KEYS)
        self.assertEqual(tuning["teleop"]["gripper_max_speed_mm_s"], 40)
        self.assertEqual(tuning["directions"], [-1, 1, 1, 1, -1, -1])
        self.assertEqual(len(tuning["policy"]), 7)
        self.assertTrue(all(set(policy) == POLICY_KEYS for policy in tuning["policy"]))
        self.assertIsNone(self.manager.worker)
        self.assertEqual(self.manager.state, "idle")
        self.assertNotIn(str(self.root), json.dumps(tuning))

    def test_save_reloads_a_verifiable_profile_and_propagates_all_seven_teleop_fields(self):
        old_session = json.loads(self.profile.paths["session_file"].read_text())
        old_profile = deepcopy(self.profile.data)
        immutable = {
            self.root / "calibration.json": (self.root / "calibration.json").read_bytes(),
            self.root / "limits.json": (self.root / "limits.json").read_bytes(),
            self.profile.paths["urdf"]: self.profile.paths["urdf"].read_bytes(),
            self.profile.paths["sdk_config"]: self.profile.paths["sdk_config"].read_bytes(),
        }
        files_before = {p.relative_to(self.root) for p in self.root.rglob("*") if p.is_file()}
        payload = self.edited_payload()
        code, result = self.request("POST", "/api/tuning", payload)
        self.assertEqual(code, 200, result)
        reloaded = Profile(self.profile.path, purpose="inspect")
        reloaded.verify(self.binding)
        session = reloaded.session
        for key in ("max_speed_deg_per_sec", "max_target_step_deg", "gripper_max_speed_mm_s"):
            self.assertEqual(session["robot"][key], payload["teleop"][key])
            old_session["robot"][key] = payload["teleop"][key]
        for key in ("filter_min_cutoff_hz", "filter_beta"):
            self.assertEqual(session["teleop"][key], payload["teleop"][key])
            old_session["teleop"][key] = payload["teleop"][key]
        self.assertEqual(session["fps"], 75)
        self.assertEqual(session["status_rate_hz"], 4)
        old_session.update(fps=75, status_rate_hz=4)
        self.assertEqual(json.loads(reloaded.paths["session_file"].read_text()), old_session)
        for index, updated in enumerate(payload["policy"]):
            old_profile["policy"][index].update(updated)
            for key in POLICY_KEYS:
                self.assertEqual(reloaded.policy[index][key], updated[key])
        self.assertEqual(reloaded.data, old_profile, "Editing tuning also modified a hardware guard or mapping")
        for path, original in immutable.items():
            self.assertEqual(path.read_bytes(), original)
        self.assertEqual({p.relative_to(self.root) for p in self.root.rglob("*") if p.is_file()}, files_before)
        self.assertIsNone(self.manager.worker)
        state = self.request()[1]
        self.assertEqual(state["tuning"]["teleop"], payload["teleop"])
        self.assertEqual(state["tuning"]["policy"], payload["policy"])
        self.assertIs(self.web.profile, self.manager.profile)

    def test_legacy_six_field_request_preserves_selected_gripper_speed(self):
        session_path = self.profile.paths["session_file"]
        for selected, beta in ((None, 0.65), (67.25, 0.8)):
            with self.subTest(selected_speed=selected):
                session = json.loads(session_path.read_text())
                if selected is None:
                    session["robot"].pop("gripper_max_speed_mm_s", None)
                else:
                    session["robot"]["gripper_max_speed_mm_s"] = selected
                session_path.write_text(json.dumps(session))
                self.profile = Profile(self.profile.path, purpose="inspect")
                self.manager.profile = self.web.profile = self.profile
                self.binding.write_text(json.dumps(self.profile.binding()))
                value = self.payload()
                del value["teleop"]["gripper_max_speed_mm_s"]
                value["teleop"]["filter_beta"] = beta
                before_request = deepcopy(value)
                code, result = self.request("POST", "/api/tuning", value)
                self.assertEqual(code, 200, result)
                self.assertEqual(value, before_request)
                speed = 40 if selected is None else selected
                self.assertEqual(result["teleop"]["gripper_max_speed_mm_s"], speed)
                saved = Profile(self.profile.path, purpose="inspect")
                saved.verify(self.binding)
                session["robot"]["gripper_max_speed_mm_s"] = speed
                session["teleop"]["filter_beta"] = beta
                self.assertEqual(json.loads(session_path.read_text()), session)

    def test_directions_save_existing_signs_and_feed_startup_and_pose_inverse_without_recalibration(self):
        session_path = self.profile.paths["session_file"]
        session = json.loads(session_path.read_text())
        # Keep an independently selected gripper inversion and nondefault filters.
        session["teleop"].update(invert_gripper=True, filter_min_cutoff_hz=6.25, filter_beta=0.45)
        session_path.write_text(json.dumps(session))
        self.profile = Profile(self.profile.path, purpose="inspect")
        self.manager.profile = self.web.profile = self.profile
        self.binding.write_text(json.dumps(self.profile.binding()))
        before_profile = deepcopy(self.profile.data)
        calibration_path = self.root / "calibration.json"
        before_calibration = calibration_path.read_bytes()
        before_limits = (self.root / "limits.json").read_bytes()
        payload = self.payload()
        payload["directions"] = [1, -1, -1, 1, -1, 1]
        code, result = self.request("POST", "/api/tuning", payload)
        self.assertEqual(code, 200, result)
        self.assertEqual(result["directions"], payload["directions"])
        reloaded = Profile(self.profile.path, purpose="inspect")
        reloaded.verify(self.binding)
        session["teleop"]["signs"] = payload["directions"]
        session["robot"]["gripper_max_speed_mm_s"] = 40
        self.assertEqual(json.loads(session_path.read_text()), session)
        self.assertEqual(reloaded.data, before_profile)
        self.assertEqual(calibration_path.read_bytes(), before_calibration)
        self.assertEqual((self.root / "limits.json").read_bytes(), before_limits)
        self.assertTrue(reloaded.session["teleop"]["invert_gripper"])
        self.assertEqual(self.request()[1]["tuning"]["directions"], payload["directions"])
        angles = {index: index + 1.0 for index in range(7)}
        expected = [sign * math.radians(angles[index]) for index, sign in enumerate(payload["directions"])]
        follower_q = expected + [0.0]
        startup = check_startup_pose(reloaded, follower_q, angles)
        self.assertEqual(startup["leader_target_sdk"][:6], expected)
        reference = current_alignment_reference(reloaded, follower_q)
        self.assertTrue(reference["available"], reference)
        for actual, leader_angle in zip(reference["leader_home_deg"], list(angles.values())[:6]):
            self.assertAlmostEqual(actual, leader_angle)
        self.assertIsNone(self.manager.worker)

    def test_directions_require_exactly_six_strict_numeric_signs(self):
        for directions in (
            None, "1,-1,-1,1,-1,1", {}, [], [1] * 5, [1] * 7,
            [True, 1, 1, 1, 1, 1], [False, 1, 1, 1, 1, 1],
            ["-1", 1, 1, 1, 1, 1], [None, 1, 1, 1, 1, 1],
            [0, 1, 1, 1, 1, 1], [2, 1, 1, 1, 1, 1], [0.999, 1, 1, 1, 1, 1],
            [float("nan"), 1, 1, 1, 1, 1], [float("inf"), 1, 1, 1, 1, 1],
            [10**1000, 1, 1, 1, 1, 1],
        ):
            value = self.payload()
            value["directions"] = directions
            with self.subTest(directions=directions):
                self.assert_rejected_without_write(value)
        # JSON numeric 1.0 / -1.0 are valid signs, normalized to integers on disk.
        value = self.payload()
        value["directions"] = [1.0, -1.0, -1.0, 1.0, -1.0, 1.0]
        code, result = self.request("POST", "/api/tuning", value)
        self.assertEqual(code, 200, result)
        saved = json.loads(self.profile.paths["session_file"].read_text())["teleop"]["signs"]
        self.assertTrue(all(type(sign) is int for sign in saved))

    def test_direction_changes_keep_stopped_state_token_origin_and_binding_protections(self):
        value = self.payload()
        value["directions"] = [1, -1, -1, 1, -1, 1]
        for state in ("active", "starting", "stopping"):
            self.manager.state = state
            with self.subTest(state=state):
                self.assert_rejected_without_write(value, expected=409)
        self.manager.state = "idle"
        self.assert_rejected_without_write(value, expected=403, token=False)
        self.assert_rejected_without_write(value, expected=403, origin="https://example.com")
        calibration = self.root / "calibration.json"
        calibration.write_bytes(calibration.read_bytes() + b"\n")
        self.assert_rejected_without_write(value, expected=409)

    def test_active_starting_stopping_and_live_worker_reject_edits(self):
        payload = self.edited_payload()
        for state in ("starting", "active", "stopping", "unknown_future_state"):
            with self.subTest(state=state):
                self.manager.state = state
                self.assertFalse(self.request()[1]["tuning"]["editable"])
                self.assert_rejected_without_write(payload, expected=409)
        for state in ("idle", "stopped", "error"):
            with self.subTest(live_worker_state=state):
                self.manager.state = state
                self.manager.worker = SimpleNamespace(is_alive=lambda: True)
                self.assertFalse(self.request()[1]["tuning"]["editable"])
                self.assert_rejected_without_write(payload, expected=409)

    def test_stopped_error_and_exited_worker_allow_saving(self):
        for state in ("stopped", "error"):
            with self.subTest(state=state):
                self.manager.state = state
                self.manager.worker = SimpleNamespace(is_alive=lambda: False)
                self.assertTrue(self.request()[1]["tuning"]["editable"])
                code, result = self.request("POST", "/api/tuning", self.edited_payload())
                self.assertEqual(code, 200, result)
                Profile(self.profile.path, purpose="inspect").verify(self.binding)

    def test_closed_dashboard_cannot_save(self):
        payload = self.edited_payload()
        self.manager.closed = True
        self.assertFalse(self.request()[1]["tuning"]["editable"])
        self.assert_rejected_without_write(payload, expected=409)

    def test_teleop_only_edit_preserves_reviewed_and_trial_axis_permissions(self):
        self.enable_fixed_fixture()
        original = deepcopy(self.profile.commissioning)
        payload = self.payload()
        payload["teleop"]["filter_beta"] = 0.4
        code, result = self.request("POST", "/api/tuning", payload)
        self.assertEqual(code, 200, result)
        saved = Profile(self.profile.path, purpose="inspect")
        saved.verify(self.binding)
        self.assertEqual(saved.commissioning, original)
        self.assertEqual(saved.fixed_threshold_ready_axes, (True, False, False, True, True, True, True))
        self.assertEqual(saved.fixed_threshold_trial_axes, (False, True, True, False, False, False, False))

    def test_changed_measured_policy_returns_only_that_axis_to_trial(self):
        self.enable_fixed_fixture()
        payload = self.payload()
        payload["policy"][0]["deadzone_nm"] += 0.1
        code, result = self.request("POST", "/api/tuning", payload)
        self.assertEqual(code, 200, result)
        saved = Profile(self.profile.path, purpose="inspect")
        saved.verify(self.binding)
        self.assertEqual(saved.fixed_threshold_ready_axes, (False, False, False, True, True, True, True))
        self.assertEqual(saved.fixed_threshold_trial_axes, (True, True, True, False, False, False, False))

    def test_reviewed_nonengineering_profile_cannot_be_edited(self):
        reviewed = Profile(self.root / "profile.json")
        self.manager.profile = self.web.profile = reviewed
        self.assertFalse(self.request()[1]["tuning"]["editable"])
        self.assert_rejected_without_write(self.edited_payload(), expected=409)

    def test_exact_payload_and_seven_complete_policy_rows_are_required(self):
        payload = self.payload()
        cases = [None, [], {}, {"teleop": payload["teleop"]}, dict(payload, axes=[])]
        for key in TELEOP_KEYS - {"gripper_max_speed_mm_s"}:
            value = deepcopy(payload)
            del value["teleop"][key]
            cases.append(value)
        for count in (0, 6, 8):
            value = deepcopy(payload)
            value["policy"] = (value["policy"] * 2)[:count]
            cases.append(value)
        value = deepcopy(payload)
        value["policy"][2].pop("filter_s")
        cases.append(value)
        value = deepcopy(payload)
        value["policy"][1]["hold_error"] = 1
        cases.append(value)
        value = deepcopy(payload)
        value["teleop"]["signs"] = [-1] * 6
        cases.append(value)
        for index, value in enumerate(cases):
            with self.subTest(case=index):
                self.assert_rejected_without_write(value)

    def test_bool_strings_nonfinite_and_invalid_json_are_rejected(self):
        payload = self.payload()
        for section, keys in (("teleop", TELEOP_KEYS), ("policy", POLICY_KEYS)):
            for key in keys:
                for invalid in (True, False, "1", None, float("nan"), float("inf")):
                    value = deepcopy(payload)
                    target = value[section] if section == "teleop" else value[section][3]
                    target[key] = invalid
                    with self.subTest(section=section, key=key, invalid=invalid):
                        self.assert_rejected_without_write(value)
        for raw in ('{"teleop":', "null", "[]", ""):
            with self.subTest(raw=raw):
                self.assert_rejected_without_write(raw=raw)

    def test_teleop_ranges_cannot_raise_speed_step_or_lower_frequency_past_guards(self):
        payload = self.payload()
        cases = {
            "max_speed_deg_per_sec": (0.9, 100.1),
            "max_target_step_deg": (0.09, 2.01),
            "gripper_max_speed_mm_s": (0.99, 80.01),
            "filter_min_cutoff_hz": (0.009, 100.01),
            "filter_beta": (-0.01, 10.01),
            "control_rate_hz": (1, 59, 100.1, 75.5),
            "status_rate_hz": (0.99, 20.01),
        }
        for key, invalids in cases.items():
            for invalid in invalids:
                value = deepcopy(payload)
                value["teleop"][key] = invalid
                with self.subTest(key=key, invalid=invalid):
                    self.assert_rejected_without_write(value)

    def test_policy_invalid_ranges_are_rejected_without_loosening_hidden_hold_settings(self):
        payload = self.payload()
        for key in POLICY_KEYS:
            value = deepcopy(payload)
            value["policy"][0][key] = -0.001 if key in {
                "deadzone_nm", "velocity_margin", "acceleration_margin",
            } else 0
            with self.subTest(key=key):
                self.assert_rejected_without_write(value)

    def test_token_and_origin_are_required_before_any_mutation(self):
        value = self.edited_payload()
        self.assert_rejected_without_write(value, expected=403, token=False)
        self.assert_rejected_without_write(value, expected=403, origin="https://example.com")

    def test_changed_bound_resources_are_not_silently_reauthorized(self):
        value = self.edited_payload()
        for path in (
            self.profile.paths["urdf"], self.profile.paths["sdk_config"],
            self.root / "calibration.json", self.root / "limits.json",
            self.profile.paths["session_file"], self.profile.path,
        ):
            original = path.read_bytes()
            try:
                path.write_bytes(original + b"\n")
                before = self.current_bytes()
                code, result = self.request("POST", "/api/tuning", value)
                with self.subTest(path=path.name):
                    self.assertIn(code, (400, 409), result)
                    self.assertEqual(self.current_bytes(), before)
            finally:
                path.write_bytes(original)
        original_binding = self.profile.binding()
        changed_binding = deepcopy(original_binding)
        changed_binding["implementation"]["foreign-source.py"] = "different"
        with patch.object(Profile, "binding", return_value=changed_binding):
            before = self.current_bytes()
            code, result = self.request("POST", "/api/tuning", value)
            self.assertIn(code, (400, 409), result)
            self.assertEqual(self.current_bytes(), before)

    def test_failed_binding_commit_rolls_back_all_three_files_and_removes_temporary_files(self):
        from stararm_lumos_feedback import tuning

        before = self.current_bytes()
        files_before = {p.relative_to(self.root) for p in self.root.rglob("*") if p.is_file()}
        real_write = tuning._atomic_write
        failed = False

        def fail_once(path, data):
            nonlocal failed
            if Path(path) == self.binding and not failed:
                failed = True
                raise OSError("injected binding commit failure")
            return real_write(path, data)

        with patch.object(tuning, "_atomic_write", side_effect=fail_once):
            code, result = self.request("POST", "/api/tuning", self.edited_payload())
        self.assertTrue(failed, "Fault injection did not reach the binding commit")
        self.assertGreaterEqual(code, 400, result)
        self.assertEqual(self.current_bytes(), before)
        self.assertEqual({p.relative_to(self.root) for p in self.root.rglob("*") if p.is_file()}, files_before)
        Profile(self.profile.path, purpose="inspect").verify(self.binding)

    def test_resource_changed_at_binding_commit_is_not_silently_reauthorized(self):
        from stararm_lumos_feedback import tuning

        value = self.edited_payload()
        before = self.current_bytes()
        urdf = self.profile.paths["urdf"]
        original_urdf = urdf.read_bytes()
        real_write = tuning._atomic_write
        changed = False

        def change_model_once(path, data):
            nonlocal changed
            result = real_write(path, data)
            if Path(path) == self.binding and not changed:
                changed = True
                urdf.write_bytes(original_urdf + b"\n")
            return result

        try:
            with patch.object(tuning, "_atomic_write", side_effect=change_model_once):
                code, result = self.request("POST", "/api/tuning", value)
            self.assertTrue(changed, "Fault injection did not reach the binding commit")
            self.assertIn(code, (400, 409), result)
            self.assertEqual(self.current_bytes(), before)
            self.assertEqual(urdf.read_bytes(), original_urdf + b"\n", "Rollback overwrote an external model edit")
        finally:
            urdf.write_bytes(original_urdf)
        Profile(self.profile.path, purpose="inspect").verify(self.binding)


if __name__ == "__main__":
    unittest.main()
