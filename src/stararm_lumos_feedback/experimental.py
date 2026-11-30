"""Explicit damping experiments with separately declared model mass coverage.

An operator's unloaded declaration is not evidence that the URDF contains the
complete gripper mass. Startup-reference mode records absolute model residuals
without removing a fitted mean and freezes them before output. Its optional
local reference compares residuals inside one stationary neighborhood. Fixed
mode uses only configured deadzones and motion margins after a short fresh-data
warmup. Unreviewed axes remain blocked unless an operator explicitly requests
an unmeasured trial in the bound profile; this does not establish tuning. Fixed
mode never records or subtracts a startup reference. Both require the
runtime's real native-release and follow-command authorization.
"""

import math
import time
from copy import deepcopy

from .baseline import BaselineEstimator
from .config import (
    experimental_ceiling,
    experimental_observer,
    fixed_threshold_ready_axes,
    fixed_threshold_status,
    fixed_threshold_trial_axes,
    native_button_startup_required,
)
from .control import Controller

EXPERIMENT_RISE_MW_S = 100.0
BASELINE_GROUPS = {"arm": (0, 1, 2, 3, 4, 5), "gripper": (6,)}


class ExperimentalDampingController(Controller):
    def __init__(self, profile, caps, *, clock=None):
        options = getattr(profile, "experimental_damping", None)
        if (
            getattr(profile, "engineering", False) is not True
            or not isinstance(options, dict)
            or options.get("authorized") is not True
            or options.get("unloaded_confirmed") is not True
            or options.get("native_button_required") is not True
            or "max_mw" not in options
        ):
            raise ValueError("Experimental damping requires its explicit unloaded engineering contract")
        self.ceiling_mw = experimental_ceiling(options.get("max_mw"), getattr(profile, "data", None))
        if self.ceiling_mw is None and getattr(profile, "mass_confirmed", False) is not True:
            raise ValueError("Removing the experimental cap requires confirmed URDF mass coverage")
        self.local_reference_enabled = options.get("local_reference_enabled", False)
        if type(self.local_reference_enabled) is not bool:
            raise ValueError("local_reference_enabled must be boolean")
        self.threshold_mode = options.get("threshold_mode", "startup_reference")
        self.dynamics_observer = experimental_observer(options)
        self.native_button_startup_required = native_button_startup_required(options)
        self.fixed_threshold_status = fixed_threshold_status(getattr(profile, "commissioning", None))
        self.fixed_threshold_ready_axes = tuple(fixed_threshold_ready_axes(getattr(profile, "commissioning", None)))
        self.fixed_threshold_trial_axes = tuple(fixed_threshold_trial_axes(getattr(profile, "commissioning", None)))
        # Preserve the existing scalar's meaning: all seven axes are reviewed.
        self.fixed_threshold_ready = all(self.fixed_threshold_ready_axes)
        if self.threshold_mode not in ("fixed", "startup_reference"):
            raise ValueError("threshold_mode must be fixed or startup_reference")
        if any(self.fixed_threshold_trial_axes) and self.threshold_mode != "fixed":
            raise ValueError("Unmeasured operator trials require fixed thresholds")
        if self.threshold_mode == "fixed" and self.local_reference_enabled:
            raise ValueError("Fixed thresholds cannot use a local residual reference")
        if self.threshold_mode == "fixed" and getattr(profile, "mass_confirmed", False) is not True:
            raise ValueError("Fixed thresholds require confirmed URDF mass coverage")
        if self.local_reference_enabled and getattr(profile, "mass_confirmed", False) is not True:
            raise ValueError("Local residual reference requires confirmed URDF mass coverage")
        super().__init__(profile, caps)
        self.clock = time.monotonic if clock is None else clock
        # Both estimators still observe all seven actual positions and speeds.
        # Only target-arrival admission and the statistics used for output are
        # independent, so moving the gripper cannot qualify an arm baseline.
        self.baseline = BaselineEstimator(profile)
        self.aligned_dynamics = None
        if self.dynamics_observer == "aligned_rnea":
            from .aligned_dynamics import AlignedArmDynamics

            self.aligned_dynamics = AlignedArmDynamics(profile, self.baseline.max_gap_s)
        self._baselines = {"arm": self.baseline, "gripper": BaselineEstimator(profile)}
        self._frozen_baselines = {}
        self._closed_baselines = {}
        self._baseline_collection_closed = False
        self._baseline_floor = [None] * 7
        self._baseline_target_anchors = {name: None for name in BASELINE_GROUPS}
        self._baseline_reasons = {name: "warming_up" for name in BASELINE_GROUPS}
        self._last_seen = None
        self._acceleration_initialized = False
        self._guard_acceleration = [0.0] * 7
        self._warmup_s = 0.0
        self._warmup_required_s = max(
            max(p["filter_s"], p["acceleration_filter_s"], p["confirm_s"])
            for p in profile.policy
        )
        if self.threshold_mode == "fixed":
            self._warmup_required_s = max(0.25, self._warmup_required_s)
            self._baseline_reasons = {name: "not_required_fixed_threshold" for name in BASELINE_GROUPS}
        robot = profile.session.get("robot", {})
        target_step = robot.get("max_target_step_deg", 2.0)
        if type(target_step) not in (int, float) or not math.isfinite(target_step) or target_step <= 0:
            raise ValueError("Local residual reference requires a positive finite target step")
        # This is an explicit local engineering neighborhood, not a measured
        # claim about residual coverage elsewhere in the arm's workspace.
        self._local_radius = [math.radians(min(2.0, target_step))] * 6 + [0.02]
        self._local_reference = None
        self._local_warmup_required_s = max(policy["filter_s"] for policy in profile.policy[:6])
        self._reset_local("waiting_arm_baseline" if self.local_reference_enabled else "disabled")
        self._state, self._reason = (
            ("waiting_native_unlock", "waiting_native_unlock") if self.threshold_mode == "fixed"
            else ("waiting_baseline", "warming_up")
        )

    def snapshot(self):
        groups = {
            name: dict(
                frozen=name in self._frozen_baselines,
                reason=self._baseline_reasons[name],
                axis_indices=list(indices),
                baseline=self._group_baseline(name),
            )
            for name, indices in BASELINE_GROUPS.items()
        }
        return dict(
            state=self._state,
            threshold_mode=self.threshold_mode,
            fixed_threshold_status=self.fixed_threshold_status,
            fixed_threshold_ready=self.fixed_threshold_ready,
            fixed_threshold_ready_axes=list(self.fixed_threshold_ready_axes),
            fixed_threshold_trial_axes=list(self.fixed_threshold_trial_axes),
            fixed_threshold_output_axes=self._output_axes(),
            native_button_startup_required=self.native_button_startup_required,
            dynamics_observer=self.dynamics_observer,
            startup_baseline_required=self.threshold_mode == "startup_reference",
            threshold_policy=(
                "configured deadzone + velocity margin * absolute velocity + "
                "acceleration margin * absolute model acceleration; no learned baseline or local reference"
                if self.threshold_mode == "fixed" else "frozen startup residual floor and engineering motion margins"
            ),
            ceiling_mw=self.ceiling_mw,
            effective_caps_mw=self.effective_caps(),
            effective_rise_mw_s=self.effective_rise_rates(),
            baseline_frozen=len(self._frozen_baselines) == len(BASELINE_GROUPS),
            baseline_ready_axes=self._ready_axes(),
            baseline_collection_closed=self._baseline_collection_closed,
            baseline_groups=groups,
            mass_confirmed=bool(getattr(self.profile, "mass_confirmed", False)),
            unloaded_confirmed=True,
            reason=self._reason,
            automatic_hold_accepted=False,
            warmup_s=self._warmup_s,
            warmup_required_s=self._warmup_required_s,
            baseline=self._combined_baseline(groups),
            baseline_coverage_accepted=False,
            motion_margin_source=(
                "configured velocity and acceleration margins; no learned baseline"
                if self.threshold_mode == "fixed"
                else "engineering baseline-floor ratios; no measured moving-load separation"
            ),
            local_reference=self._local_snapshot(),
        )

    def _ready_axes(self):
        if self.threshold_mode == "fixed":
            return list(self.fixed_threshold_ready_axes)
        return [
            name in self._frozen_baselines
            for name, indices in BASELINE_GROUPS.items() for _ in indices
        ]

    def _output_axes(self):
        """Explicit trial permission never changes measured tuning readiness."""
        if self.threshold_mode == "fixed":
            return [ready or trial for ready, trial in zip(
                self.fixed_threshold_ready_axes, self.fixed_threshold_trial_axes,
            )]
        return self._ready_axes()

    def reset_unloaded_baseline(self):
        """Begin an explicitly requested unloaded capture on the control thread.

        The runtime owns authorization and the zero-cap lock. This method never
        acquires Caps, sends a command, or changes follow targets/model data.
        """
        if self.threshold_mode == "fixed":
            raise ValueError("Fixed thresholds do not collect or recapture an unloaded baseline")
        self.baseline = BaselineEstimator(self.profile)
        self._baselines = {"arm": self.baseline, "gripper": BaselineEstimator(self.profile)}
        self._frozen_baselines = {}
        self._closed_baselines = {}
        self._baseline_collection_closed = False
        self._baseline_floor = [None] * 7
        self._baseline_target_anchors = {name: None for name in BASELINE_GROUPS}
        self._baseline_reasons = {name: "warming_up" for name in BASELINE_GROUPS}
        self.previous = self._last_seen = None
        self.velocity_bounds = [None] * 6
        self.filtered = [0.0] * 7
        self.acceleration = [0.0] * 7
        self._acceleration_initialized = False
        self._warmup_s = 0.0
        self.power = [0.0] * 7
        self.confirm = [0.0] * 7
        self.release = [0.0] * 7
        self.active = [False] * 7
        self.stall = [0.0] * 7
        self.last_error = None
        self.hold = False
        self.hold_release = 0.0
        self._local_reference = None
        self._reset_local("waiting_arm_baseline" if self.local_reference_enabled else "disabled")
        self._state, self._reason = "waiting_baseline", "warming_up"
        # Do not call snapshot here: the runtime may hold the non-reentrant
        # Caps lock while atomically checking zero caps and resetting state.
        self.telemetry = dict(requested_mw=[0.0] * 7, automatic_hold=False, model_valid=False)

    def abort_unloaded_baseline(self, reason):
        """Close a cancelled explicit capture without restoring stale data."""
        self.reset_unloaded_baseline()
        self._baseline_collection_closed = True
        self._baseline_reasons = {name: str(reason) for name in BASELINE_GROUPS}
        self._reset_local(str(reason) if self.local_reference_enabled else "disabled")
        self._state, self._reason = "model_invalid", str(reason)

    def _group_baseline(self, name):
        frozen = self._frozen_baselines.get(name)
        closed = self._closed_baselines.get(name)
        return deepcopy(frozen if frozen is not None else closed) if (
            frozen is not None or closed is not None
        ) else self._baselines[name].snapshot()

    @staticmethod
    def _combined_baseline(groups):
        """Keep legacy diagnostics without attributing one group's data to another."""
        snapshots = {name: group["baseline"] for name, group in groups.items()}
        combined = deepcopy(snapshots["arm"])
        combined["ready"] = all(
            groups[name]["frozen"] and baseline["ready"] for name, baseline in snapshots.items()
        )
        combined["current_window_qualified"] = all(
            baseline["current_window_qualified"] for baseline in snapshots.values()
        )
        for key in (
            "sample_count", "pending_stationary_sample_count", "continuous_stationary_s",
            "retained_stationary_s",
        ):
            combined[key] = min(baseline[key] for baseline in snapshots.values())
        for key in (
            "absolute_residual_max_nm", "absolute_residual_p95_nm",
            "absolute_residual_p99_nm", "recommended_deadzone_nm",
            "signed_residual_min_nm", "signed_residual_max_nm", "model_min_nm", "model_max_nm",
        ):
            values = [None] * 7
            for name, indices in BASELINE_GROUPS.items():
                statistics = snapshots[name][key]
                if groups[name]["frozen"] and statistics is not None:
                    for i in indices:
                        values[i] = statistics[i]
            combined[key] = values if any(value is not None for value in values) else None
        for key in ("coordinate_min", "coordinate_max"):
            values = [None] * 7
            for name, indices in BASELINE_GROUPS.items():
                statistics = snapshots[name]["pose_coverage"][key]
                if groups[name]["frozen"] and statistics is not None:
                    for i in indices:
                        values[i] = statistics[i]
            combined["pose_coverage"][key] = values if any(value is not None for value in values) else None
        # A seven-axis combined envelope is not one continuous qualified
        # window. The actual immutable arm reference is exposed separately.
        combined.pop("current_window_reference", None)
        return combined

    def _reset_local(self, reason):
        self._local_reason = reason
        self._local_eligible = self._local_in_region = False
        self._local_warmup_s = 0.0
        self._local_magnitude = [0.0] * 7
        self._local_filtered_distance = [0.0] * 7
        self._local_raw_excess = [0.0] * 7
        self._local_excess = [0.0] * 7
        self._local_model_allowance = [0.0] * 7
        self._local_confirm = [0.0] * 7
        self._local_used = [False] * 7
        self._local_source = ["none" if ready else "unavailable" for ready in self._ready_axes()]

    def _local_snapshot(self):
        reference = self._local_reference
        return dict(
            enabled=self.local_reference_enabled,
            available=reference is not None,
            eligible=self._local_eligible,
            in_region=self._local_in_region,
            active=any(self._local_used),
            reason=self._local_reason,
            used_axes=list(self._local_used),
            magnitude_nm=list(self._local_magnitude),
            filtered_distance_nm=list(self._local_filtered_distance),
            raw_excess_nm=list(self._local_raw_excess),
            excess_nm=list(self._local_excess),
            confirm_s=list(self._local_confirm),
            warmup_s=self._local_warmup_s,
            warmup_required_s=self._local_warmup_required_s,
            radius=list(self._local_radius),
            coordinate_min=deepcopy(reference["coordinate_min"]) if reference else None,
            coordinate_max=deepcopy(reference["coordinate_max"]) if reference else None,
            signed_residual_min_nm=deepcopy(reference["signed_residual_min_nm"]) if reference else None,
            signed_residual_max_nm=deepcopy(reference["signed_residual_max_nm"]) if reference else None,
            model_min_nm=deepcopy(reference["model_min_nm"]) if reference else None,
            model_max_nm=deepcopy(reference["model_max_nm"]) if reference else None,
            model_allowance_nm=list(self._local_model_allowance),
            torque_margin_nm=[4 * q["torque_nm"] for q in self.baseline.quantization[:6]] + [0.0],
            effective_noise_margin_nm=[
                max(policy["deadzone_nm"], 4 * quantization["torque_nm"])
                for policy, quantization in zip(self.profile.policy[:6], self.baseline.quantization[:6])
            ] + [0.0],
            source=list(self._local_source),
        )

    @staticmethod
    def _interval_distance(value, lower, upper):
        return max(0.0, lower - value, value - upper)

    def _freeze_local_reference(self, baseline):
        if not self.local_reference_enabled:
            return
        window = baseline.get("current_window_reference")
        fields = (
            "coordinate_min", "coordinate_max", "signed_residual_min_nm",
            "signed_residual_max_nm", "model_min_nm", "model_max_nm",
        )
        if not isinstance(window, dict) or window.get("ready") is not True or any(
            not isinstance(window.get(field), (list, tuple)) or len(window[field]) != 7
            or not all(type(value) in (int, float) and math.isfinite(value) for value in window[field])
            for field in fields
        ):
            self._reset_local("local_reference_unavailable")
            return
        if any(
            lower > upper
            for low, high in (
                ("coordinate_min", "coordinate_max"),
                ("signed_residual_min_nm", "signed_residual_max_nm"),
                ("model_min_nm", "model_max_nm"),
            )
            for lower, upper in zip(window[low], window[high])
        ):
            self._reset_local("local_reference_unavailable")
            return
        self._local_reference = deepcopy(window)
        self._reset_local("warming_local_reference")

    def _update_local(self, samples, residual, theory, dt):
        if not self.local_reference_enabled:
            self._reset_local("disabled")
            return
        reference = self._local_reference
        if reference is None:
            reason = "local_reference_unavailable" if self._baseline_collection_closed else "waiting_arm_baseline"
            self._reset_local(reason)
            return
        pose = [self.profile.to_model(i, sample.q) for i, sample in enumerate(samples[:6])] + [samples[6].q]
        in_region = all(
            lower - radius <= value <= upper + radius
            for value, lower, upper, radius in zip(
                pose, reference["coordinate_min"], reference["coordinate_max"], self._local_radius,
            )
        )
        if not in_region:
            self._reset_local("outside_reference_region")
            return
        stationary = all(
            abs(sample.velocity) <= 4 * quantization["velocity"]
            for sample, quantization in zip(samples, self.baseline.quantization)
        )
        motor_velocity = samples[6].motor_velocity
        stationary &= (
            motor_velocity is not None and math.isfinite(motor_velocity)
            and abs(motor_velocity) <= 4 * 2 * self.profile.axes[6]["v_max"] / 4095
        )
        if not stationary:
            self._reset_local("reference_motion")
            self._local_in_region = True
            return
        self._local_eligible = self._local_in_region = True
        self._local_warmup_s += dt
        warmed = self._local_warmup_s + 1e-9 >= self._local_warmup_required_s
        self._local_reason = "local_reference_eligible" if warmed else "warming_local_reference"
        for i, policy in enumerate(self.profile.policy[:6]):
            magnitude = self._interval_distance(
                residual[i], reference["signed_residual_min_nm"][i], reference["signed_residual_max_nm"][i],
            )
            model_allowance = self._interval_distance(
                theory[i], reference["model_min_nm"][i], reference["model_max_nm"][i],
            )
            # The extra observer must not bypass an explicitly configured
            # ordinary noise deadzone, even when it exceeds decoder noise.
            allowance = max(
                policy["deadzone_nm"], 4 * self.baseline.quantization[i]["torque_nm"],
            ) + model_allowance
            filtered = self._local_filtered_distance[i]
            filtered += (1 - math.exp(-dt / policy["filter_s"])) * (magnitude - filtered)
            self._local_magnitude[i] = magnitude
            self._local_filtered_distance[i] = filtered
            self._local_raw_excess[i] = max(0.0, magnitude - allowance)
            self._local_excess[i] = max(0.0, filtered - allowance)
            self._local_model_allowance[i] = model_allowance
            if warmed and self._local_excess[i] > 0:
                self._local_confirm[i] += dt
            else:
                self._local_confirm[i] = 0.0
        if not all(math.isfinite(value) for values in (
            self._local_magnitude, self._local_filtered_distance, self._local_raw_excess,
            self._local_excess, self._local_model_allowance, self._local_confirm,
        ) for value in values):
            self._zero_output("nonfinite_local_reference", invalid=True)
            raise RuntimeError("Non-finite local residual reference state")

    def _reset_initial_windows(self):
        if self.threshold_mode == "fixed":
            return
        if not self._baseline_collection_closed:
            for name, estimator in self._baselines.items():
                estimator.gap()
                self._baseline_target_anchors[name] = None

    def _output_state(self):
        if self.threshold_mode == "fixed":
            if any(self.fixed_threshold_trial_axes):
                return "unmeasured_trial", "operator_unmeasured_trial"
            ready = self._ready_axes()
            if not any(ready):
                return "observing_unmeasured", "fixed_thresholds_not_measured"
            if not all(ready):
                return "partially_measured", "fixed_thresholds_partially_measured"
            return "active", "fixed_threshold_damping"
        if not self._frozen_baselines:
            return "model_invalid", self._reason
        if len(self._frozen_baselines) == len(BASELINE_GROUPS):
            return "active", (
                "mass_confirmed_experimental_damping" if getattr(self.profile, "mass_confirmed", False)
                else "unconfirmed_mass_experimental_damping"
            )
        if "arm" in self._frozen_baselines:
            return "partially_active", "arm_active_gripper_baseline_unavailable"
        return "partially_active", "gripper_active_arm_baseline_unavailable"

    def _collect_initial_baselines(self, samples, residual, admission):
        if not isinstance(admission, dict):
            admission = {}
        final_target = admission.get("target")
        tolerance = admission.get("target_tolerance")
        valid_targets = (
            isinstance(final_target, (list, tuple)) and len(final_target) == 7
            and isinstance(tolerance, (list, tuple)) and len(tolerance) == 7
            and all(type(value) in (int, float) and math.isfinite(value) for value in final_target)
            and all(
                type(value) in (int, float) and math.isfinite(value) and value > 0 for value in tolerance
            )
        )
        groups = admission.get("groups")
        changed_any = False
        admitted_any = False
        ready = {}
        for name, indices in BASELINE_GROUPS.items():
            estimator = self._baselines[name]
            if groups is None:
                # Older callers authorize both groups with the common gate.
                allowed = admission.get("allowed") is True
                reason = admission.get("reason", "baseline_admission_missing")
            else:
                group = groups.get(name, {}) if isinstance(groups, dict) else {}
                declared_indices = group.get("axis_indices") if isinstance(group, dict) else None
                valid_group = (
                    isinstance(declared_indices, (list, tuple))
                    and tuple(declared_indices) == indices
                    and all(type(i) is int for i in declared_indices)
                )
                allowed = valid_group and group.get("allowed") is True
                reason = group.get("reason", "baseline_admission_missing") if valid_group else (
                    "baseline_admission_missing"
                )
                if admission.get("common_allowed") is not True:
                    allowed = False
                    reason = admission.get("reason", "baseline_admission_missing")
            if not allowed or not valid_targets:
                estimator.gap()
                self._baseline_target_anchors[name] = None
                self._baseline_reasons[name] = str(reason) if not allowed else "baseline_admission_missing"
                continue
            admitted_any = True
            anchor = self._baseline_target_anchors[name]
            # A legacy common gate described one seven-axis target window.
            # New grouped admissions only restart the corresponding group.
            anchor_indices = range(7) if groups is None else indices
            changed = anchor is None or any(
                abs(final_target[i] - anchor[i]) > tolerance[i] for i in anchor_indices
            )
            changed_any |= changed
            if changed:
                estimator.gap()
                self._baseline_target_anchors[name] = list(final_target)
            if not estimator.update(samples, residual):
                # Target and actual-position anchors share the same continuous
                # seven-axis stationary window.
                self._baseline_target_anchors[name] = list(final_target)
            baseline = estimator.snapshot()
            self._baseline_reasons[name] = (
                "waiting_stable_follow_target" if changed else "collecting_declared_unloaded_baseline"
            )
            if baseline["ready"] and baseline["current_window_qualified"]:
                ready[name] = baseline
        if ready:
            # Close the shared initial window before any output. A group that
            # did not qualify now must wait for a new session; later load or
            # native release can never silently become an unloaded baseline.
            self._baseline_collection_closed = True
            for name, indices in BASELINE_GROUPS.items():
                if name in ready:
                    baseline = deepcopy(ready[name])
                    self._frozen_baselines[name] = baseline
                    if name == "arm":
                        self._freeze_local_reference(baseline)
                    for i in indices:
                        self._baseline_floor[i] = baseline["recommended_deadzone_nm"][i]
                    self._baseline_reasons[name] = "baseline_frozen"
                else:
                    self._closed_baselines[name] = deepcopy(self._baselines[name].snapshot())
            self._local_source = ["none" if ready else "unavailable" for ready in self._ready_axes()]
            self._state, self._reason = self._output_state()
            if len(ready) == len(BASELINE_GROUPS):
                self._reason = "baseline_frozen_output_starts_on_next_new_group"
            self.telemetry.update(
                requested_mw=[0.0] * 7, experimental=self.snapshot(), local_reference=self._local_snapshot(),
            )
        else:
            reason = (
                "waiting_stable_follow_target" if changed_any else "collecting_declared_unloaded_baseline"
            ) if admitted_any else self._baseline_reasons["arm"]
            self._zero_output(reason)

    def effective_caps(self):
        caps = self.caps.effective()
        return caps if self.ceiling_mw is None else [min(self.ceiling_mw, cap) for cap in caps]

    def effective_rise_rates(self):
        rates = [policy["rise_mw_s"] for policy in self.profile.policy]
        return rates if self.ceiling_mw is None else [min(rate, EXPERIMENT_RISE_MW_S) for rate in rates]

    def _clear_output(self):
        self.power = [0.0] * 7
        self.confirm = [0.0] * 7
        self.release = [0.0] * 7
        self.active = [False] * 7
        self.stall = [0.0] * 7
        self.hold = False

    def _zero_output(self, reason, *, invalid=False):
        self._clear_output()
        self._reset_local(reason if self.local_reference_enabled else "disabled")
        self._reason = reason
        if self.threshold_mode == "fixed":
            self._state = "model_invalid" if invalid else (
                "warming_up" if reason in ("warming_up", "feedback_gap", "waiting_history")
                else "waiting_follow_command" if "follow" in reason
                else "waiting_native_unlock"
            )
        else:
            self._state = "model_invalid" if invalid or self._baseline_collection_closed else "waiting_baseline"
        self.telemetry.update(
            requested_mw=[0.0] * 7,
            automatic_hold=False,
            experimental=self.snapshot(),
            local_reference=self._local_snapshot(),
        )

    def gap(self):
        super().gap()
        if self.aligned_dynamics is not None:
            self.aligned_dynamics.reset()
            self._clear_aligned_telemetry("feedback_gap")
        self.filtered = [0.0] * 7
        self._acceleration_initialized = False
        self._warmup_s = 0.0
        self._reset_initial_windows()
        self.telemetry["model_valid"] = False
        self._zero_output("feedback_gap")

    def inhibit(self, reason):
        """Immediately suppress output without erasing a valid model or baseline."""
        if self.aligned_dynamics is not None:
            self.aligned_dynamics.reset(self.previous[:6] if self.previous is not None else None)
            self.filtered = [0.0] * 7
            self._warmup_s = 0.0
            self._acceleration_initialized = False
            self._clear_aligned_telemetry(str(reason))
        self._reset_initial_windows()
        self._zero_output(str(reason))

    def _clear_aligned_telemetry(self, reason):
        self.telemetry.update(
            aligned_dynamics=dict(valid=False, reason=reason), model_valid=False,
            model_nm=[None] * 7, residual_nm=[None] * 7, filtered_residual_nm=[None] * 7,
        )

    def _invalid_model(self, reason, samples, *, reset_aligned=True, waiting=False):
        if self.aligned_dynamics is not None and reset_aligned:
            self.aligned_dynamics.reset(samples[:6])
            self.telemetry["aligned_dynamics"] = dict(valid=False, reason=reason)
        self._warmup_s = 0.0
        self.filtered = [0.0] * 7
        self._reset_initial_windows()
        self.telemetry.update(
            q_sdk=[s.q for s in samples],
            velocity=[s.velocity for s in samples],
            acceleration=list(self.acceleration),
            model_valid=False,
            model_nm=[None] * 7,
            residual_nm=[None] * 7,
            filtered_residual_nm=[None] * 7,
        )
        self._zero_output(reason, invalid=not waiting)
        return False

    def update(self, samples, target, desired, *, baseline_admission=None, arm_history=None):
        samples = tuple(samples)
        if len(samples) != 7 or any(
            type(s.sequence) is not int or s.sequence <= 0
            or not all(math.isfinite(x) for x in (s.q, s.velocity, s.torque, s.temperature, s.stamp))
            for s in samples
        ):
            if self.aligned_dynamics is not None:
                self.aligned_dynamics.reset()
                self._clear_aligned_telemetry("nonfinite_or_invalid_feedback")
            self._zero_output("nonfinite_or_invalid_feedback", invalid=True)
            raise RuntimeError("Experimental damping requires seven finite real feedback samples")
        now = self.clock()
        if not math.isfinite(now) or any(
            not 0 <= now - s.stamp <= a["max_age_s"] for s, a in zip(samples, self.profile.axes)
        ):
            self.gap()
            return self._invalid_model("feedback_not_fresh", samples)
        if self._last_seen is not None and any(
            s.sequence <= old.sequence or s.stamp <= old.stamp
            for s, old in zip(samples, self._last_seen)
        ):
            self.gap()
            return self._invalid_model("feedback_not_new", samples)
        self._last_seen = samples
        if self.threshold_mode == "fixed" and (
            not isinstance(baseline_admission, dict) or baseline_admission.get("common_allowed") is not True
        ):
            # This is independent of arrival or stationarity. The runtime must
            # prove real native release and at least one successful follow
            # command on every update; a legacy baseline gate cannot do so.
            self.previous = samples
            self._warmup_s = 0.0
            self.filtered = [0.0] * 7
            self._acceleration_initialized = False
            if self.aligned_dynamics is not None:
                self.aligned_dynamics.reset(samples[:6])
                self._clear_aligned_telemetry("waiting_native_unlock")
            reason = baseline_admission.get("reason") if isinstance(baseline_admission, dict) else None
            self._zero_output(reason if isinstance(reason, str) and reason else "waiting_native_unlock")
            return False
        if self.previous is None:
            self.previous = samples
            if self.aligned_dynamics is not None:
                self.aligned_dynamics.reset(samples[:6])
                self._clear_aligned_telemetry("warming_up")
            self._zero_output("warming_up")
            return False
        intervals = [s.stamp - old.stamp for s, old in zip(samples, self.previous)]
        if max(intervals) > self.baseline.max_gap_s:
            self.gap()
            self.previous = samples
            return False
        dt = min(intervals)
        if dt <= 0:
            self.gap()
            return False
        raw_acceleration = [(s.velocity - old.velocity) / step for s, old, step in zip(samples, self.previous, intervals)]
        acceleration = []
        previous_acceleration = self._guard_acceleration if self.aligned_dynamics is not None else self.acceleration
        for raw, previous, step, policy in zip(raw_acceleration, previous_acceleration, intervals, self.profile.policy):
            value = raw if not self._acceleration_initialized else (
                previous + (1 - math.exp(-step / policy["acceleration_filter_s"])) * (raw - previous)
            )
            acceleration.append(value)
        self.previous = samples
        self.acceleration = acceleration
        self._guard_acceleration = list(acceleration)
        self._acceleration_initialized = True
        self.telemetry["raw_acceleration"] = raw_acceleration
        if not all(math.isfinite(value) for value in acceleration + raw_acceleration):
            if self.aligned_dynamics is not None:
                self.aligned_dynamics.reset(samples[:6])
                self._clear_aligned_telemetry("nonfinite_acceleration")
            self._zero_output("nonfinite_acceleration", invalid=True)
            raise RuntimeError("Non-finite experimental acceleration estimate")
        if any(abs(value) > axis["max_acceleration"] for value, axis in zip(acceleration, self.profile.axes)):
            return self._invalid_model("filtered_acceleration_outside_model_range", samples)
        if any(abs(s.velocity) > a["max_velocity"] for s, a in zip(samples, self.profile.axes)):
            return self._invalid_model("velocity_outside_model_range", samples)
        q = [self.profile.to_model(i, s.q) for i, s in enumerate(samples[:6])]
        velocity = [s.velocity for s in samples]
        measured = [s.torque for s in samples]
        filter_intervals = [dt] * 7
        aligned = None
        try:
            if self.aligned_dynamics is not None:
                aligned = self.aligned_dynamics.update(arm_history, samples[:6], now=now)
                if aligned is None:
                    reason = self.aligned_dynamics.reason
                    self.telemetry["aligned_dynamics"] = dict(valid=False, reason=reason)
                    return self._invalid_model(
                        reason, samples, reset_aligned=False, waiting=reason == "waiting_history",
                    )
                q = aligned["q_urdf"]
                velocity[:6] = aligned["velocity"]
                acceleration[:6] = aligned["acceleration"]
                measured[:6] = aligned["measured_nm"]
                theory = aligned["model_nm"] + [0.0]
                filter_intervals = [aligned["dt_s"]] * 6 + [intervals[6]]
                dt = min(dt, *filter_intervals)
                self.telemetry["aligned_dynamics"] = dict(aligned, valid=True)
            else:
                theory = self.profile.model.evaluate(q, velocity[:6], acceleration[:6]) + [0.0]
            residual = [value - expected for value, expected in zip(measured, theory)]
            if not all(math.isfinite(value) for value in theory + residual):
                raise RuntimeError("Non-finite experimental dynamics/residual state")
        except Exception:
            if self.aligned_dynamics is not None:
                self.aligned_dynamics.reset(samples[:6])
                self._clear_aligned_telemetry("model_evaluation_failed")
            self._zero_output("model_evaluation_failed", invalid=True)
            raise
        self._warmup_s += dt
        for i, (value, policy, step) in enumerate(zip(residual, self.profile.policy, filter_intervals)):
            self.filtered[i] += (1 - math.exp(-step / policy["filter_s"])) * (value - self.filtered[i])
        if not all(math.isfinite(value) for value in self.filtered):
            if self.aligned_dynamics is not None:
                self.aligned_dynamics.reset(samples[:6])
                self._clear_aligned_telemetry("nonfinite_filtered_residual")
            self._zero_output("nonfinite_filtered_residual", invalid=True)
            raise RuntimeError("Non-finite experimental residual filter state")
        self.telemetry = dict(
            q_sdk=[s.q for s in samples], q_urdf=q,
            velocity=velocity, acceleration=list(acceleration),
            raw_acceleration=raw_acceleration,
            measured_nm=measured, model_nm=theory,
            residual_nm=residual, filtered_residual_nm=list(self.filtered),
            temperature_c=[s.temperature for s in samples],
            model_valid=True, automatic_hold=False, current_ma=[None] * 7,
            pose=self.pose(q),
        )
        if aligned is not None:
            # Explicit model-time data is separate from the live geometry and
            # latest raw torque that runtime.publish keeps displaying.
            self.telemetry["aligned_dynamics"] = dict(aligned, valid=True)
            self.telemetry["current_measured_nm"] = [s.torque for s in samples]
        if self.threshold_mode == "startup_reference" and not self._baseline_collection_closed:
            # Runtime proves native release, command progress and arrival for
            # each group before its stationary observations may qualify.
            self._collect_initial_baselines(samples, residual, baseline_admission)
            return True
        if self._warmup_s + 1e-9 < self._warmup_required_s:
            self._zero_output("warming_up")
            return True
        thresholds = []
        caps = self.effective_caps()
        rise_rates = self.effective_rise_rates()
        ready_axes = self._output_axes()
        self._update_local(samples, residual, theory, dt)
        self._local_used = [False] * 7
        self._local_source = ["none" if ready else "unavailable" for ready in ready_axes]
        for i, (sample, policy, axis, cap, rise_rate) in enumerate(
            zip(samples, self.profile.policy, self.profile.axes, caps, rise_rates)
        ):
            if self.threshold_mode == "startup_reference" and self._baseline_floor[i] is None:
                thresholds.append(None)
                self.power[i] = self.confirm[i] = self.release[i] = 0.0
                self.active[i] = False
                continue
            base = policy["deadzone_nm"] if self.threshold_mode == "fixed" else max(
                policy["deadzone_nm"], self._baseline_floor[i],
            )
            # The extra allowance is deliberately labeled an engineering
            # choice. A stationary baseline cannot characterize moving error.
            motion = 0.0 if self.threshold_mode == "fixed" else (
                2 * base * min(1.0, abs(sample.velocity) / axis["max_velocity"])
                + 2 * base * min(1.0, abs(acceleration[i]) / axis["max_acceleration"])
            )
            threshold = (
                base + motion + policy["velocity_margin"] * abs(velocity[i])
                + policy["acceleration_margin"] * abs(acceleration[i])
            )
            thresholds.append(threshold)
            if self.threshold_mode == "fixed" and not ready_axes[i]:
                # Keep observing the actual model and filtered residual above.
                # Defaults alone cannot authorize load confirmation or power.
                # An unmeasured trial needs separate explicit bound permission.
                self.power[i] = self.confirm[i] = self.release[i] = self.stall[i] = 0.0
                self.active[i] = False
                continue
            magnitude = abs(self.filtered[i])
            if magnitude > threshold:
                self.confirm[i] += filter_intervals[i]
                self.release[i] = 0.0
                if self.confirm[i] >= policy["confirm_s"]:
                    self.active[i] = True
            else:
                self.confirm[i] = 0.0
                self.release[i] += filter_intervals[i]
                if self.release[i] >= policy["release_s"]:
                    self.active[i] = False
            absolute_excess = max(0.0, magnitude - threshold) if self.active[i] else 0.0
            local_excess = self._local_excess[i] if (
                i < 6 and self._local_eligible
                and self._local_confirm[i] >= policy["confirm_s"]
            ) else 0.0
            # Each observer confirms its own evidence. They share the same
            # output scale and rate limits, and can never add their requests.
            selected_excess = max(absolute_excess, local_excess)
            fraction = min(1.0, selected_excess / policy["full_scale_nm"])
            requested = cap * fraction
            if requested > 0:
                use_local = local_excess > absolute_excess
                self._local_used[i] = use_local
                self._local_source[i] = "local_reference" if use_local else "absolute"
            rate = rise_rate if requested > self.power[i] else policy["fall_mw_s"]
            # Catching up a historical observation must not grant a larger
            # physical output step than the current real-feedback interval.
            step = rate * min(dt, filter_intervals[i])
            self.power[i] += max(-step, min(step, requested - self.power[i]))
            self.power[i] = min(cap, max(0.0, self.power[i]))
        self.hold = False
        self._state, self._reason = self._output_state()
        self.telemetry.update(
            deadzone_nm=thresholds, requested_mw=list(self.power), experimental=self.snapshot(),
            local_reference=self._local_snapshot(),
        )
        return True

    def outputs(self, manual_hold):
        # Software HOLD remains disabled with or without an extra experiment
        # cap. Native button-board arbitration belongs to the runtime.
        if len(self.power) != 7 or any(
            type(power) not in (int, float) or not math.isfinite(power) or power < 0
            for power in self.power
        ):
            self._zero_output("nonfinite_or_invalid_power", invalid=True)
            raise RuntimeError("Experimental power state must contain seven finite nonnegative values")
        if self.threshold_mode == "fixed":
            # A second boundary guard also covers stale or injected power;
            # preserve reviewed axes and model/native/warmup diagnostics.
            for i, ready in enumerate(self._output_axes()):
                if not ready:
                    self.power[i] = self.confirm[i] = self.release[i] = self.stall[i] = 0.0
                    self.active[i] = False
            self.hold = False
            if not all(self._output_axes()):
                self.telemetry["requested_mw"] = list(self.power)
        return [max(0.0, min(cap, power)) for power, cap in zip(self.power, self.effective_caps())], [False] * 7
