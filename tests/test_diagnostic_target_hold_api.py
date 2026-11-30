"""Local diagnostic requests queue on the existing hardware owner only."""

import http.client
import json
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import test_feedback_web_motion as web_motion_tests


class DiagnosticTargetHoldApiTests(unittest.TestCase):
    setUp = web_motion_tests.WebMotionTests.setUp

    def post(self, value, *, token=True, origin=None):
        headers = {"Content-Type": "application/json"}
        if token:
            headers["X-Feedback-Token"] = self.dashboard.token
        if origin is not None:
            headers["Origin"] = origin
        client = http.client.HTTPConnection("127.0.0.1", self.dashboard.server.server_port, timeout=2)
        try:
            client.request("POST", "/api/diagnostic-target-hold", json.dumps(value), headers)
            response = client.getresponse()
            return response.status, json.loads(response.read())
        finally:
            client.close()

    def test_strict_boolean_body_and_local_token_are_required(self):
        request = Mock(return_value={"diagnostic_target_hold": {"state": "pending"}})
        self.dashboard.connection = SimpleNamespace(request_diagnostic_hold=request)
        for value in ({}, None, [], True, {"enabled": 1}, {"enabled": "true"},
                      {"enabled": None}, {"enabled": True, "target": [0] * 6}):
            with self.subTest(value=value):
                self.assertEqual(self.post(value)[0], 400)
        self.assertEqual(self.post({"enabled": True}, token=False)[0], 403)
        self.assertEqual(self.post({"enabled": True}, origin="https://example.invalid")[0], 403)
        request.assert_not_called()
        for enabled in (True, False):
            self.assertEqual(self.post({"enabled": enabled})[0], 200)
            request.assert_called_with(enabled)

    def test_idle_other_modes_and_stopping_cannot_queue(self):
        self.dashboard.connection = self.manager
        self.manager.threshold_mode = "fixed"
        for mode, state in (("experiment", "idle"), ("follow", "active"),
                            ("monitor", "active"), ("experiment", "stopping")):
            self.manager.mode, self.manager.state = mode, state
            with self.subTest(mode=mode, state=state):
                self.assertEqual(self.post({"enabled": True})[0], 409)
        self.assertIsNone(self.manager.worker)

    def test_request_releases_connection_lock_and_status_uses_cached_state(self):
        self.dashboard.connection = self.manager
        self.addCleanup(setattr, self.manager, "worker", None)
        self.manager.worker = SimpleNamespace(is_alive=lambda: True)
        self.manager.mode, self.manager.state = "experiment", "active"
        self.manager.threshold_mode = "fixed"

        def queue(enabled):
            self.assertFalse(self.manager.lock._is_owned())
            return dict(state="pending" if enabled else "release_pending", reason="queued", arm_target_sdk_rad=None)

        self.manager.observer = SimpleNamespace(
            request_diagnostic_hold=Mock(side_effect=queue),
            diagnostic_hold_status=Mock(side_effect=AssertionError("status must use cached primitives")),
        )
        self.assertEqual(self.post({"enabled": True})[1]["diagnostic_target_hold"]["state"], "pending")
        with self.manager.lock:
            self.assertEqual(self.manager.status()["diagnostic_target_hold"]["state"], "pending")
            self.manager.publish("active")
        self.assertEqual(self.post({"enabled": False})[1]["diagnostic_target_hold"]["state"], "release_pending")

    def test_changed_session_cannot_advertise_an_accepted_request(self):
        self.dashboard.connection = self.manager
        self.addCleanup(setattr, self.manager, "worker", None)
        self.manager.worker = SimpleNamespace(is_alive=lambda: True)
        self.manager.mode, self.manager.state = "experiment", "active"
        self.manager.threshold_mode = "fixed"

        def queue(enabled):
            self.manager.cancel.set()
            return dict(state="pending", reason="queued", arm_target_sdk_rad=None)

        self.manager.observer = SimpleNamespace(request_diagnostic_hold=queue)
        self.assertEqual(self.post({"enabled": True})[0], 409)
        self.assertEqual(self.manager.status()["diagnostic_target_hold"]["state"], "inactive")

    def test_replaced_observer_cannot_accept_an_old_request(self):
        self.dashboard.connection = self.manager
        self.addCleanup(setattr, self.manager, "worker", None)
        self.manager.worker = SimpleNamespace(is_alive=lambda: True)
        self.manager.mode, self.manager.state = "experiment", "active"
        self.manager.threshold_mode = "fixed"

        def queue(enabled):
            self.manager.observer = object()
            return dict(state="pending", reason="queued", arm_target_sdk_rad=None)

        self.manager.observer = SimpleNamespace(request_diagnostic_hold=queue)
        self.assertEqual(self.post({"enabled": True})[0], 409)
        self.assertEqual(self.manager.status()["diagnostic_target_hold"]["state"], "inactive")

    def test_control_publication_updates_connection_hold_cache(self):
        held = dict(state="active", reason="holding", arm_target_sdk_rad=[0.1] * 6)

        def create(profile, caps, publication, cancel, mode, **options):
            return SimpleNamespace(run=lambda: publication.publish(
                status="active", mode=mode, diagnostic_target_hold=held,
            ))

        self.manager.mode = "experiment"
        self.manager._run_motion(self.profile, create, Mock(), Mock())
        self.assertEqual(self.manager.status()["diagnostic_target_hold"], held)
        self.assertEqual(self.dashboard.state["diagnostic_target_hold"], held)

    def test_late_queued_reply_cannot_replace_newer_control_or_request_state(self):
        self.dashboard.connection = self.manager
        self.addCleanup(setattr, self.manager, "worker", None)
        self.manager.worker = SimpleNamespace(is_alive=lambda: True)
        self.manager.mode, self.manager.state = "experiment", "active"
        self.manager.threshold_mode = "fixed"
        for newer in ("active", "release_pending"):
            def queue(enabled):
                with self.manager.lock:
                    self.manager._diagnostic_hold_status = dict(
                        state=newer, reason="newer", arm_target_sdk_rad=[0.1] * 6,
                    )
                return dict(state="pending", reason="older", arm_target_sdk_rad=None)

            self.manager.observer = SimpleNamespace(request_diagnostic_hold=queue)
            with self.subTest(newer=newer):
                state = self.post({"enabled": True})[1]["diagnostic_target_hold"]
                self.assertEqual(state["state"], newer)
                self.assertEqual(state["reason"], "newer")
