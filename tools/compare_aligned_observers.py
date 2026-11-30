"""Bounded, offline comparison of asynchronous synthetic dynamics observers.

No hardware is opened, no runtime settings are written, and no files are saved.
Source rates and phases are illustrative timing assumptions, not measurements
of Lumos firmware. All torques use the same coupled URDF as the observers.
"""

import argparse
import importlib.util
import json
import math
from collections import Counter
from copy import deepcopy
from pathlib import Path

from stararm_lumos_feedback.config import Profile, number
from stararm_lumos_feedback.control import Caps
from stararm_lumos_feedback.experimental import ExperimentalDampingController
from stararm_lumos_feedback.model import JOINTS, vector
from stararm_lumos_feedback.transport import ARM_HISTORY_MAX_SAMPLES, Sample

_SPEC = importlib.util.spec_from_file_location(
    "_synthetic_dynamics_comparison", Path(__file__).with_name("compare_dynamic_observers.py"),
)
_SYNTHETIC = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(_SYNTHETIC)
synthetic_samples = _SYNTHETIC.synthetic_samples
MAX_SOURCE_SAMPLES = 72_000


def _controllers(profile, clock):
    options = profile.experimental_damping
    if not isinstance(options, dict) or options.get("threshold_mode") != "fixed":
        raise ValueError("Comparison requires an explicitly fixed-threshold experiment profile")
    result = {}
    for observer in ("filtered_acceleration", "aligned_rnea"):
        isolated = deepcopy(profile)
        isolated.experimental_damping["dynamics_observer"] = observer
        # Caps are prediction-only objects: never load dashboard or local caps.
        result[observer] = ExperimentalDampingController(isolated, Caps(), clock=clock)
    return result


def compare(profile, *, duration_s=4.0, frequency_hz=0.5, amplitude_deg=20.0,
            moving_axes=(2,), center=None, load_nm=(0.0,) * 6, quantized=False,
            source_rates_hz=(200,) * 6, gap_at_s=None, gap_duration_s=0.2):
    """Compare controller predictions on identical, staggered synthetic frames."""
    number(duration_s, "duration_s", 2, 30)
    number(frequency_hz, "frequency_hz", 0, 1)
    number(amplitude_deg, "amplitude_deg", 0, 45)
    if not moving_axes or any(type(i) is not int or not 0 <= i < 6 for i in moving_axes):
        raise ValueError("moving_axes requires zero-based arm indices 0..5")
    if len(set(moving_axes)) != len(moving_axes):
        raise ValueError("moving_axes must not repeat")
    if type(quantized) is not bool:
        raise ValueError("quantized must be boolean")
    if len(source_rates_hz) != 6 or any(type(x) is not int or x not in (200, 400) for x in source_rates_hz):
        raise ValueError("source_rates_hz requires six rates, each 200 or 400 Hz")
    if sum(math.ceil(duration_s * rate) for rate in source_rates_hz) > MAX_SOURCE_SAMPLES:
        raise ValueError("Synthetic source sample bound exceeded")
    rate = profile.session.get("fps", 30)
    if type(rate) is not int or not 1 <= rate <= 100:
        raise ValueError("Control rate must be an integer in 1..100 Hz")
    load = vector(load_nm, 6, "external joint load Nm")
    center = vector(center if center is not None else [
        sum(profile.model.limits[name]) / 2 for name in JOINTS
    ], 6, "center URDF radians")
    amplitude, omega = math.radians(amplitude_deg), 2 * math.pi * frequency_hz
    for i, name in enumerate(JOINTS):
        extent = amplitude if i in moving_axes else 0
        lo, hi = profile.model.limits[name]
        if center[i] - extent < lo or center[i] + extent > hi:
            raise ValueError("Synthetic trajectory exceeds URDF limits")
        sdk_lo, sdk_hi = sorted((
            (value - profile.axes[i]["urdf_offset"]) / profile.axes[i]["urdf_scale"]
            for value in (center[i] - extent, center[i] + extent)
        ))
        if sdk_lo < profile.limits[0][i] or sdk_hi > profile.limits[1][i]:
            raise ValueError("Synthetic trajectory exceeds profile limits")
        if extent * omega > profile.axes[i]["max_velocity"]:
            raise ValueError("Synthetic speed exceeds profile model range")
        if extent * omega**2 > profile.axes[i]["max_acceleration"]:
            raise ValueError("Synthetic acceleration exceeds profile model range")
    if gap_at_s is not None:
        number(gap_at_s, "gap_at_s", 0)
        number(gap_duration_s, "gap_duration_s", 0.1)
        if not 0 < gap_at_s < gap_at_s + gap_duration_s < duration_s:
            raise ValueError("Gap must be >=0.1 s and entirely inside the trajectory")
    now = [10.0]
    controllers = _controllers(profile, lambda: now[0])
    phases = [i * 0.8 / (6 * source_rate) for i, source_rate in enumerate(source_rates_hz)]
    histories, source_numbers = [[] for _ in range(6)], [0] * 6
    summaries = {name: dict(max_filtered_residual_nm=[0.0] * 6, predicted_max_mw=[0.0] * 6,
                            expected_model_rejections=Counter(), state_counts=Counter(), reason_counts=Counter())
                 for name in controllers}
    compared, generated, dropped, gap_ticks = 0, 0, 0, 0
    final = None
    for control_sequence in range(1, math.floor(duration_s * rate) + 1):
        t = control_sequence / rate
        now[0] = 10 + t
        for i, source_rate in enumerate(source_rates_hz):
            while True:
                sequence = source_numbers[i] + 1
                sample_t = sequence / source_rate + phases[i]
                if sample_t > t:
                    break
                source_numbers[i] = sequence
                if gap_at_s is not None and gap_at_s <= sample_t < gap_at_s + gap_duration_s:
                    dropped += 1
                    continue
                samples = synthetic_samples(
                    profile, sample_t, sequence, moving_axes=moving_axes, amplitude=amplitude,
                    frequency=frequency_hz, center=center, load=load, quantized=quantized,
                )
                histories[i].append(samples[i])
                generated += 1
            histories[i] = histories[i][-ARM_HISTORY_MAX_SAMPLES:]
        if any(not row for row in histories):
            raise ValueError("No initial synthetic CAN sample for every axis")
        latest = tuple(row[-1] for row in histories) + (
            Sample(0.5, 0, 0, 30, now[0], control_sequence, -0.7014613048553252, 0, 1000 + t),
        )
        target = [sample.q for sample in latest]
        history = tuple(tuple(row) for row in histories)
        gap_active = gap_at_s is not None and gap_at_s <= t < gap_at_s + gap_duration_s
        initial_window = t <= 4 / rate
        recovery_window = gap_at_s is not None and gap_at_s <= t <= gap_at_s + gap_duration_s + 4 / rate
        states, updated = {}, {}
        for name, controller in controllers.items():
            updated[name] = controller.update(
                latest, target, target, baseline_admission={"common_allowed": True},
                **({"arm_history": history} if name == "aligned_rnea" else {}),
            )
            state = states[name] = controller.snapshot()
            summaries[name]["state_counts"][state["state"]] += 1
            summaries[name]["reason_counts"][state["reason"]] += 1
            if state["reason"] == "waiting_history" and not (initial_window or recovery_window):
                raise ValueError(f"{name} lost its synthetic history window at {t:.6f} s")
            if state["state"] == "model_invalid":
                reason = state["reason"]
                expected = (reason == "waiting_history" and (initial_window or recovery_window)) or (
                    reason in ("feedback_not_fresh", "feedback_not_new", "history_gap") and recovery_window
                )
                if not expected:
                    raise ValueError(f"{name} rejected synthetic data at {t:.6f} s: {reason}")
                summaries[name]["expected_model_rejections"][reason] += 1
                if any(controller.outputs(False)[0]):
                    raise RuntimeError("Invalid synthetic model retained predicted output")
        if gap_active:
            gap_ticks += 1
        # Compare valid observations independently of the fixed-output gate.
        # Both need their own post-reset warmup; invalid samples never count as zero.
        if all(updated[name] and controllers[name].telemetry.get("model_valid") is True
               and state["warmup_s"] >= max(1.0, state["warmup_required_s"])
               for name, state in states.items()):
            compared += 1
            final = {}
            for name, controller in controllers.items():
                residual = controller.telemetry["filtered_residual_nm"][:6]
                predicted = controller.outputs(False)[0][:6]
                final[name] = list(residual)
                for key, values in (("max_filtered_residual_nm", residual), ("predicted_max_mw", predicted)):
                    summaries[name][key] = [max(old, abs(value))
                                            for old, value in zip(summaries[name][key], values)]
    if compared == 0:
        raise ValueError("No comparable post-warmup samples; zero output is not an improvement result")
    for name in summaries:
        summaries[name]["final_comparable_filtered_residual_nm"] = final[name]
        summaries[name]["fixed_threshold_status"] = controllers[name].fixed_threshold_status
        ready = controllers[name].snapshot()["fixed_threshold_ready_axes"]
        summaries[name]["damping_output_permitted"] = any(ready)
        summaries[name]["damping_output_permitted_axes"] = ready
    return dict(
        synthetic_only=True, hardware_output=False, input_profile_modified=False,
        memory_observer_selection_overrides=True, baseline_learning=False,
        compared_samples=compared, control_rate_hz=rate, duration_s=duration_s,
        source_rates_hz=list(source_rates_hz), source_phases_s=phases,
        source_samples_generated=generated, source_samples_dropped=dropped, injected_gap_control_ticks=gap_ticks,
        moving_axes=[i + 1 for i in moving_axes], center_urdf_rad=list(center),
        amplitude_deg=amplitude_deg, frequency_hz=frequency_hz, external_load_nm=list(load), quantized=quantized,
        observers=summaries,
        limitations=[
            "Asynchronous source rates and phases are synthetic assumptions, not measured manufacturer timing",
            "Kernel and monotonic clocks have one exact constant offset; no transport latency or clock jitter",
            "Synthetic torque uses the same URDF; physical inertias, friction and torque scaling are not validated",
            "Quantization is ideal nearest-code rounding, not measured firmware noise",
            "Predicted mW are isolated controller calculations; no native button or hardware output is exercised",
            "A bounded aligned window adds model latency; static persistent model errors remain unresolved",
            "Unmeasured fixed thresholds force predicted mW to zero; compare residuals, not zero power, for model error",
        ],
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--profile", required=True)
    parser.add_argument("--duration", type=float, default=4.0)
    parser.add_argument("--frequency", type=float, default=0.5)
    parser.add_argument("--amplitude-deg", type=float, default=20.0)
    parser.add_argument("--axes", type=int, nargs="+", default=[3], help="Moving arm axes, 1..6")
    parser.add_argument("--center-deg", type=float, nargs=6)
    parser.add_argument("--load-nm", type=float, nargs=6, default=[0.0] * 6)
    parser.add_argument("--source-rates", type=int, nargs=6, default=[200] * 6, choices=(200, 400))
    parser.add_argument("--quantized", action="store_true")
    parser.add_argument("--gap-at", type=float)
    parser.add_argument("--gap-duration", type=float, default=0.2)
    args = parser.parse_args(argv)
    try:
        result = compare(
            Profile(args.profile, purpose="experiment"), duration_s=args.duration,
            frequency_hz=args.frequency, amplitude_deg=args.amplitude_deg,
            moving_axes=tuple(i - 1 for i in args.axes), load_nm=args.load_nm,
            center=None if args.center_deg is None else list(map(math.radians, args.center_deg)),
            quantized=args.quantized, source_rates_hz=args.source_rates,
            gap_at_s=args.gap_at, gap_duration_s=args.gap_duration,
        )
    except (ValueError, OSError, RuntimeError) as error:
        parser.error(str(error))
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
