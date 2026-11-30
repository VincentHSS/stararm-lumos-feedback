"""Offline physical-opening slew limits; no motor or SDK connection is made."""

import json
import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from test_feedback_runtime import FakeRobot, FixtureCase, LiveMonitor

from lerobot_robot_lumos_stararm102.config import LumosConfig
from stararm_lumos_feedback.config import Profile, validate_gripper_speed_mm_s
from stararm_lumos_feedback.control import Caps
from stararm_lumos_feedback.runtime import Session


class GripperSpeedLimitTests(FixtureCase):
    def make_session(self, speed=None):
        if speed is not None:
            self.profile.session["robot"]["gripper_max_speed_mm_s"] = speed
        session = Session(self.profile, FakeRobot(), None, Caps(), mode="follow",
                          monitor=LiveMonitor(self.profile))
        return session

    @staticmethod
    def command(session, stamp, desired=1, measured=.4):
        action = {"gripper.pos": desired, "joint_1.pos": .2}
        samples = [SimpleNamespace(q=0) for _ in range(6)] + [SimpleNamespace(q=measured)]
        with patch("stararm_lumos_feedback.runtime.time.monotonic", return_value=stamp):
            result = session.limited_gripper_action(action, samples)
        # The caller's action stays intact; a send completion commits the
        # returned target, exactly as the normal runtime does.
        assert action == {"gripper.pos": desired, "joint_1.pos": .2}
        session._gripper_last_target = result["gripper.pos"]
        return result["gripper.pos"]

    def test_missing_setting_retains_legacy_40_mm_s_without_rewriting_session(self):
        path = self.profile.paths["session_file"]
        original = path.read_bytes()
        session = self.make_session()
        self.assertEqual(LumosConfig().gripper_max_speed_mm_s, 40)
        self.assertEqual(self.profile.gripper_max_speed_mm_s, 40)
        self.assertEqual(session.gripper_max_opening_per_s, .5)
        self.assertNotIn("gripper_max_speed_mm_s", self.profile.session["robot"])
        self.assertEqual(path.read_bytes(), original)
        self.assertEqual(self.command(session, 10), .4)
        self.assertAlmostEqual(self.command(session, 10.01), .405)

    def test_selected_physical_speed_uses_type_lj_width_in_both_directions(self):
        for speed in (1, 40, 60, 67.25, 80):
            with self.subTest(speed=speed):
                session = self.make_session(speed)
                self.assertEqual(session.gripper_width_mm, 80)
                self.assertAlmostEqual(session.gripper_max_opening_per_s, speed / 80)
                self.assertEqual(self.command(session, 10), .4)
                opened = self.command(session, 10.01)
                self.assertAlmostEqual((opened - .4) * 80, speed * .01)
                closed = self.command(session, 10.02, desired=0)
                self.assertAlmostEqual(closed, .4)

    def test_first_target_holds_measured_position_even_with_fast_setting(self):
        session = self.make_session(80)
        self.assertEqual(self.command(session, 10, desired=0, measured=.83), .83)
        self.assertAlmostEqual(self.command(session, 10.01, desired=0), .82)

    def test_long_gap_cannot_exceed_original_step_or_elapsed_credit(self):
        for speed, expected in ((1, .0005), (40, .02), (60, .02), (80, .02)):
            with self.subTest(speed=speed):
                session = self.make_session(speed)
                self.command(session, 10)
                # Still <= 0.02 opening per update; a very slow setting also
                # earns only 40 ms of its rate despite the scheduling delay.
                self.assertAlmostEqual(self.command(session, 1010) - .4, expected)

    def test_target_range_and_no_elapsed_time_keep_existing_limits(self):
        session = self.make_session(80)
        self.command(session, 10, measured=.999)
        self.assertEqual(self.command(session, 10), .999)
        self.assertEqual(self.command(session, 10.01, desired=4), 1)
        session._gripper_last_target = .001
        self.assertEqual(self.command(session, 10.02, desired=-4), 0)

    def test_invalid_setting_is_rejected_by_profile_and_adapter_before_connection(self):
        path = self.profile.paths["session_file"]
        original = json.loads(path.read_text())
        invalid = (None, True, False, "60", 0, .999, 80.001,
                   math.nan, math.inf, -math.inf, 10 ** 400, [], {})
        for value in invalid:
            with self.subTest(value=repr(value)):
                with self.assertRaises(ValueError):
                    validate_gripper_speed_mm_s(value)
                with self.assertRaises(ValueError):
                    LumosConfig(gripper_max_speed_mm_s=value)
                original["robot"]["gripper_max_speed_mm_s"] = value
                path.write_text(json.dumps(original))
                with self.assertRaises(ValueError):
                    Profile(self.profile.path)

    def test_profile_load_and_telemetry_report_selected_speed_and_unchanged_caps(self):
        path = self.profile.paths["session_file"]
        data = json.loads(path.read_text())
        data["robot"]["gripper_max_speed_mm_s"] = 60
        path.write_text(json.dumps(data))
        self.profile = Profile(self.profile.path)
        session = self.make_session()
        self.assertEqual(self.profile.gripper_max_speed_mm_s, 60)
        session.controller = SimpleNamespace(telemetry={}, hold=False, outputs=lambda manual: ([0] * 7, [False] * 7))
        session.reader = SimpleNamespace(manual_hold=False, latest={})
        session.transport = SimpleNamespace(ids=range(7))
        published = {}
        session.dashboard = SimpleNamespace(publish=lambda **values: published.update(values))
        session.publish("active")
        limits = published["gripper_target_limits"]
        self.assertEqual(limits["max_speed_mm_s"], 60)
        self.assertEqual(limits["full_opening_mm"], 80)
        self.assertEqual(limits["max_opening_per_s"], .75)
        self.assertEqual(limits["max_step_opening"], .02)
        self.assertEqual(limits["max_elapsed_credit_s"], .04)


if __name__ == "__main__":
    unittest.main()
