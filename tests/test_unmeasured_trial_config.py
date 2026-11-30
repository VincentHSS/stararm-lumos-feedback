"""Offline contract checks; operator trials never assert hardware tuning."""

import json
from copy import deepcopy

from test_feedback_runtime import FixtureCase

from stararm_lumos_feedback.config import Profile, fixed_threshold_trial_axes


class UnmeasuredTrialConfigTests(FixtureCase):
    def make_data(self):
        data = deepcopy(self.profile.data)
        data.update(version=3, commissioning=dict(
            status="engineering_initial", force_authorized=False, mass_coverage_inferred=False,
            allowed_modes=["inspect", "follow", "monitor", "experiment"],
            fixed_threshold_status="partially_measured",
            fixed_threshold_review=dict(basis="Synthetic reviewed fixture only.", axes=[0, 3, 4, 5, 6]),
            experimental_damping=dict(
                authorized=True, unloaded_confirmed=True, max_mw=None, native_button_required=True,
                threshold_mode="fixed", local_reference_enabled=False,
                operator_unmeasured_trial=dict(
                    authorized=True, axes=[1, 2], basis="Synthetic operator request, not hardware tuning.",
                ),
            ),
        ))
        return data

    def load(self, data):
        self.profile.path.write_text(json.dumps(data))
        return Profile(self.profile.path, purpose="experiment")

    def test_default_is_no_trial_and_preserves_fixed_tuning_semantics(self):
        for commissioning in (None, {}, {"experimental_damping": {}}, {"experimental_damping": None}):
            with self.subTest(commissioning=commissioning):
                self.assertEqual(fixed_threshold_trial_axes(commissioning), [False] * 7)
        self.assertEqual(self.profile.fixed_threshold_trial_axes, (False,) * 7)
        data = self.make_data()
        data["commissioning"]["experimental_damping"].pop("operator_unmeasured_trial")
        profile = self.load(data)
        self.assertEqual(profile.fixed_threshold_trial_axes, (False,) * 7)
        self.assertEqual(profile.fixed_threshold_status, "partially_measured")
        self.assertEqual(profile.fixed_threshold_ready_axes, (True, False, False, True, True, True, True))

    def test_explicit_trial_is_separate_from_ready_and_retains_policy(self):
        data = self.make_data()
        options = data["commissioning"]["experimental_damping"]
        trial = options.pop("operator_unmeasured_trial")
        without_trial = self.load(data)
        unchanged = {
            key: deepcopy(without_trial.data[key]) for key in ("axes", "policy", "guards")
        }
        options["operator_unmeasured_trial"] = trial
        profile = self.load(data)
        self.assertEqual(profile.fixed_threshold_trial_axes, (False, True, True, False, False, False, False))
        self.assertIsInstance(profile.fixed_threshold_trial_axes, tuple)
        self.assertEqual(profile.fixed_threshold_status, "partially_measured")
        self.assertEqual(profile.fixed_threshold_ready_axes, (True, False, False, True, True, True, True))
        for key, before in unchanged.items():
            with self.subTest(key=key):
                self.assertEqual(profile.data[key], before)

    def test_trial_declaration_has_exact_fields_and_explicit_true_authorization(self):
        for trial in (
            None, False, [], {}, {"authorized": True, "axes": [1]},
            {"authorized": True, "axes": [1], "basis": "test", "extra": True},
            *({"authorized": value, "axes": [1], "basis": "test"}
              for value in (False, None, 0, 1, "true", [], {})),
            *({"authorized": True, "axes": [1], "basis": value}
              for value in (None, False, 1, "", "  ", [], {})),
        ):
            data = self.make_data()
            data["commissioning"]["experimental_damping"]["operator_unmeasured_trial"] = trial
            with self.subTest(trial=trial), self.assertRaisesRegex(ValueError, "operator_unmeasured_trial"):
                self.load(data)

    def test_trial_axes_require_nonempty_unique_integer_indices(self):
        for axes in (None, True, 1, "1", {}, [], [1, 1], [True], [1.0], ["1"], [-1], [7], [[1]],
                     list(range(8))):
            data = self.make_data()
            data["commissioning"]["experimental_damping"]["operator_unmeasured_trial"]["axes"] = axes
            with self.subTest(axes=axes), self.assertRaisesRegex(ValueError, "operator_unmeasured_trial.axes"):
                self.load(data)
        data = self.make_data()
        commissioning = data["commissioning"]
        commissioning["fixed_threshold_status"] = "not_measured"
        commissioning.pop("fixed_threshold_review")
        commissioning["experimental_damping"]["operator_unmeasured_trial"]["axes"] = list(range(7))
        profile = self.load(data)
        self.assertEqual(profile.fixed_threshold_trial_axes, (True,) * 7)
        self.assertEqual(profile.fixed_threshold_ready_axes, (False,) * 7)
        self.assertEqual(profile.fixed_threshold_status, "not_measured")

    def test_trial_requires_fixed_policy_without_local_reference(self):
        for mode in (None, "startup_reference"):
            data = self.make_data()
            options = data["commissioning"]["experimental_damping"]
            if mode is None:
                options.pop("threshold_mode")
            else:
                options["threshold_mode"] = mode
            with self.subTest(mode=mode), self.assertRaisesRegex(ValueError, "requires fixed"):
                self.load(data)
        for value in (True, None, 0, 1, "false", [], {}):
            data = self.make_data()
            data["commissioning"]["experimental_damping"]["local_reference_enabled"] = value
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, "local residual reference"):
                self.load(data)
        data = self.make_data()
        data["commissioning"]["experimental_damping"].pop("local_reference_enabled")
        self.assertEqual(self.load(data).fixed_threshold_trial_axes[1:3], (True, True))

    def test_trial_cannot_overlap_measured_axes(self):
        for status, axes in (("partially_measured", [0]), ("partially_measured", [1, 3]), ("measured", [1, 2])):
            data = self.make_data()
            commissioning = data["commissioning"]
            commissioning["fixed_threshold_status"] = status
            if status == "measured":
                commissioning["fixed_threshold_review"].pop("axes")
            commissioning["experimental_damping"]["operator_unmeasured_trial"]["axes"] = axes
            with self.subTest(status=status, axes=axes), self.assertRaisesRegex(ValueError, "must not overlap"):
                self.load(data)

    def test_trial_and_each_changed_field_invalidate_normal_binding(self):
        data = self.make_data()
        without_trial = deepcopy(data)
        without_trial["commissioning"]["experimental_damping"].pop("operator_unmeasured_trial")
        old_profile = self.load(without_trial)
        old_binding = old_profile.binding()
        binding_path = self.root / "trial.binding.json"
        binding_path.write_text(json.dumps(old_binding))
        profile = self.load(data)
        self.assertNotEqual(profile.binding(), old_binding)
        with self.assertRaisesRegex(ValueError, "regenerate"):
            profile.verify(binding_path)
        binding_path.write_text(json.dumps(profile.binding()))
        profile.verify(binding_path)
        for field, value in (("axes", [1]), ("basis", "Changed explicit operator request.")):
            changed = deepcopy(data)
            changed["commissioning"]["experimental_damping"]["operator_unmeasured_trial"][field] = value
            with self.subTest(field=field), self.assertRaisesRegex(ValueError, "regenerate"):
                self.load(changed).verify(binding_path)

    def test_trial_does_not_admit_engineering_run_or_replace_existing_authorization(self):
        data = self.make_data()
        profile = self.load(data)
        with self.assertRaisesRegex(ValueError, "cannot enable force"):
            Profile(profile.path, purpose="run")
        for field in ("authorized", "unloaded_confirmed", "native_button_required"):
            invalid = deepcopy(data)
            invalid["commissioning"]["experimental_damping"][field] = False
            with self.subTest(field=field), self.assertRaisesRegex(ValueError, "explicit authorization"):
                self.load(invalid)
