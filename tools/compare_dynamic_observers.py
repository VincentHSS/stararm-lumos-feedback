"""Offline synthetic observer comparison; never authorize or send hardware output.

The candidate uses a backward velocity difference in RNEA, then filters the
complete residual. It is a diagnostic, not a replacement runtime controller.
Its samples must be synchronous; asynchronous CAN alignment is not implemented.
Only a bounded console summary is produced. No capture or output-file option.
"""

import argparse
import json
import math

from stararm_lumos_feedback.config import Profile
from stararm_lumos_feedback.control import Caps
from stararm_lumos_feedback.experimental import ExperimentalDampingController
from stararm_lumos_feedback.model import JOINTS, vector
from stararm_lumos_feedback.transport import Sample


class FiniteDifferenceResidual:
    """Diagnostic only: no caps, load learning, commands, or hardware imports."""

    def __init__(self, profile, max_gap_s):
        self.profile, self.max_gap_s = profile, max_gap_s
        self.previous = None
        self.filtered = [0.0] * 6
        self.gaps = 0

    def update(self, samples):
        if len(samples) != 7:
            raise ValueError("Expected seven synchronous synthetic samples")
        for sample in samples:
            vector((sample.q, sample.velocity, sample.torque, sample.stamp), 4, "sample")
        if max(s.stamp for s in samples) - min(s.stamp for s in samples) > 1e-9:
            self.previous = None
            self.filtered = [0.0] * 6
            raise ValueError("Candidate does not align unequal per-axis timestamps")
        previous, self.previous = self.previous, tuple(samples)
        if previous is None:
            return None
        dt = samples[0].stamp - previous[0].stamp
        if dt <= 0 or any(s.sequence <= old.sequence for s, old in zip(samples, previous)):
            self.previous = None
            self.filtered = [0.0] * 6
            raise ValueError("Candidate requires new increasing synthetic samples")
        if dt > self.max_gap_s:
            self.filtered = [0.0] * 6
            self.gaps += 1
            return None  # This group starts a new segment, never a cross-gap derivative.
        acceleration = [(s.velocity - old.velocity) / dt for s, old in zip(samples[:6], previous[:6])]
        q = [self.profile.to_model(i, s.q) for i, s in enumerate(samples[:6])]
        theory = self.profile.model.evaluate(q, [s.velocity for s in samples[:6]], acceleration)
        for i, (sample, expected, policy) in enumerate(zip(samples[:6], theory, self.profile.policy)):
            residual = sample.torque - expected
            self.filtered[i] += (1 - math.exp(-dt / policy["filter_s"])) * (residual - self.filtered[i])
        return list(self.filtered)


def quantize(value, maximum, bits):
    """Ideal nearest-code quantizer; not a measured motor firmware noise model."""
    if not -maximum <= value <= maximum:
        raise ValueError("Synthetic state exceeds declared decoder range; refusing clipping")
    levels = (1 << bits) - 1
    code = round((value / maximum + 1) * levels / 2)
    return (2 * code / levels - 1) * maximum


def synthetic_samples(profile, t, sequence, *, moving_axes, amplitude, frequency, center, load, quantized):
    """Analytic joint trajectory and torque from the same full coupled model."""
    q, velocity, acceleration = list(center), [0.0] * 6, [0.0] * 6
    omega = 2 * math.pi * frequency
    for i in moving_axes:
        q[i] += amplitude * math.sin(omega * t)
        velocity[i] = amplitude * omega * math.cos(omega * t)
        acceleration[i] = -amplitude * omega * omega * math.sin(omega * t)
    torque = [a + b for a, b in zip(profile.model.evaluate(q, velocity, acceleration), load)]
    samples = []
    for i, axis in enumerate(profile.axes[:6]):
        sdk_q = (q[i] - axis["urdf_offset"]) / axis["urdf_scale"]
        if quantized:
            raw_q = (sdk_q - axis["sdk_offset"]) / axis["sdk_scale"]
            sdk_q = quantize(raw_q, axis["p_max"], 16) * axis["sdk_scale"] + axis["sdk_offset"]
            scale = axis["sdk_scale"] * axis["urdf_scale"]
            velocity[i] = quantize(velocity[i] / scale, axis["v_max"], 12) * scale
            torque[i] = quantize(torque[i] / axis["torque_scale"], axis["t_max"], 12) * axis["torque_scale"]
        samples.append(Sample(sdk_q, velocity[i], torque[i], 30, 10 + t, sequence,
                              kernel_timestamp=1000 + t))
    # Fixed mid-open gripper supplies the controller's seventh required sample;
    # it is not part of this six-axis inverse-dynamics comparison.
    samples.append(Sample(0.5, 0, 0, 30, 10 + t, sequence, -0.7014613048553252, 0, 1000 + t))
    return tuple(samples)


def compare(profile, *, duration_s=8.0, frequency_hz=0.5, amplitude_deg=20.0,
            moving_axes=(2,), center=None, load_nm=(0.0,) * 6, quantized=False,
            gap_at_s=None, gap_duration_s=0.2):
    """Return bounded synthetic statistics; the profile and live caps are untouched."""
    if not 2 <= duration_s <= 30 or not math.isfinite(duration_s):
        raise ValueError("duration_s must be finite and between 2 and 30")
    if not 0 <= frequency_hz <= 1 or not 0 <= amplitude_deg <= 45:
        raise ValueError("frequency must be 0..1 Hz and amplitude 0..45 degrees")
    if not moving_axes or any(type(i) is not int or not 0 <= i < 6 for i in moving_axes):
        raise ValueError("moving_axes requires zero-based arm indices 0..5")
    if len(set(moving_axes)) != len(moving_axes):
        raise ValueError("moving_axes must not repeat")
    if type(quantized) is not bool:
        raise ValueError("quantized must be boolean")
    load = vector(load_nm, 6, "external joint load Nm")
    center = vector(center if center is not None else [
        sum(profile.model.limits[name]) / 2 for name in JOINTS
    ], 6, "center URDF radians")
    amplitude = math.radians(amplitude_deg)
    for i, name in enumerate(JOINTS):
        extent = amplitude if i in moving_axes else 0
        lo, hi = profile.model.limits[name]
        if center[i] - extent < lo or center[i] + extent > hi:
            raise ValueError("Synthetic trajectory exceeds URDF limits")
        if extent * 2 * math.pi * frequency_hz > profile.axes[i]["max_velocity"]:
            raise ValueError("Synthetic speed exceeds profile model range")
        if extent * (2 * math.pi * frequency_hz) ** 2 > profile.axes[i]["max_acceleration"]:
            raise ValueError("Synthetic acceleration exceeds profile model range")
    if gap_at_s is not None and not (
        math.isfinite(gap_at_s) and math.isfinite(gap_duration_s)
        and 0 < gap_at_s < gap_at_s + gap_duration_s < duration_s and gap_duration_s >= 0.1
    ):
        raise ValueError("Gap must be >=0.1 s and entirely inside the trajectory")
    if not isinstance(profile.experimental_damping, dict) or profile.experimental_damping.get("threshold_mode") != "fixed":
        raise ValueError("Comparison requires an explicitly fixed-threshold experiment profile")
    if profile.experimental_damping.get("dynamics_observer", "filtered_acceleration") != "filtered_acceleration":
        raise ValueError("Original timing comparison requires filtered_acceleration; use compare_aligned_observers.py")
    now = [10.0]
    # These are isolated in-memory prediction caps, not the dashboard Caps.
    production = ExperimentalDampingController(profile, Caps(), clock=lambda: now[0])
    candidate = FiniteDifferenceResidual(profile, production.baseline.max_gap_s)
    maxima = [[0.0] * 6 for _ in range(3)]
    accepted = 0
    final = None
    rate = profile.session.get("fps", 30)  # Controller already validates integer 1..100.
    count = round(duration_s * rate)
    for sequence in range(1, count + 2):
        t = (sequence - 1) / rate
        if gap_at_s is not None and gap_at_s <= t < gap_at_s + gap_duration_s:
            continue
        now[0] = 10 + t
        samples = synthetic_samples(profile, t, sequence, moving_axes=moving_axes, amplitude=amplitude,
                                    frequency=frequency_hz, center=center, load=load, quantized=quantized)
        target = [s.q for s in samples]
        updated = production.update(samples, target, target, baseline_admission={"common_allowed": True})
        final = candidate.update(samples)
        state = production.snapshot()
        if state["state"] == "model_invalid":
            raise ValueError(f"Production observer rejected synthetic data: {state['reason']}")
        # Ignore initial and post-gap filter warmup in both channels equally.
        if (updated and final is not None and production.telemetry.get("model_valid") is True
                and state["warmup_s"] >= max(1.0, state["warmup_required_s"])):
            accepted += 1
            for maximum, values in zip(maxima, (
                production.telemetry["filtered_residual_nm"][:6], final, production.outputs(False)[0][:6],
            )):
                for i, value in enumerate(values):
                    maximum[i] = max(maximum[i], abs(value))
    if accepted == 0:
        raise ValueError("No comparable post-warmup samples; do not interpret this as zero residual")
    return dict(
        synthetic_only=True, hardware_output=False, policy_modified=False, baseline_learning=False,
        fixed_threshold_status=production.fixed_threshold_status,
        damping_output_permitted=any(state["fixed_threshold_ready_axes"]),
        damping_output_permitted_axes=state["fixed_threshold_ready_axes"],
        compared_samples=accepted, sample_rate_hz=rate, duration_s=duration_s,
        moving_axes=[i + 1 for i in moving_axes], amplitude_deg=amplitude_deg, frequency_hz=frequency_hz,
        peak_speed_deg_s=amplitude_deg * 2 * math.pi * frequency_hz, center_urdf_rad=list(center),
        external_load_nm=list(load), quantized=quantized, candidate_gap_resets=candidate.gaps,
        production_max_filtered_residual_nm=maxima[0], candidate_max_filtered_residual_nm=maxima[1],
        production_predicted_max_mw=maxima[2], candidate_final_filtered_residual_nm=final,
        production_final_filtered_residual_nm=production.telemetry.get("filtered_residual_nm", [])[:6],
        limitations=[
            "Synthetic torque uses the same URDF; this does not validate physical parameters or torque scaling",
            "Synchronous timestamps only; candidate rejects unequal per-axis timestamps and resets across gaps",
            "Quantization is ideal nearest-code rounding; no measured firmware noise, friction, or timing jitter",
            "Raw-acceleration candidate is diagnostic only; runtime guards and hardware behavior are not validated",
            "Motion filter timing cannot explain a persistent residual at a fully stationary pose",
            "Unmeasured fixed thresholds force predicted mW to zero; compare residuals, not zero power, for model error",
        ],
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--profile", required=True)
    parser.add_argument("--duration", type=float, default=8.0)
    parser.add_argument("--frequency", type=float, default=0.5)
    parser.add_argument("--amplitude-deg", type=float, default=20.0)
    parser.add_argument("--axes", type=int, nargs="+", default=[3], help="Moving arm axes, 1..6")
    parser.add_argument("--center-deg", type=float, nargs=6)
    parser.add_argument("--load-nm", type=float, nargs=6, default=[0.0] * 6)
    parser.add_argument("--quantized", action="store_true")
    parser.add_argument("--gap-at", type=float)
    parser.add_argument("--gap-duration", type=float, default=0.2)
    args = parser.parse_args(argv)
    try:
        result = compare(Profile(args.profile, purpose="experiment"), duration_s=args.duration,
                         frequency_hz=args.frequency, amplitude_deg=args.amplitude_deg,
                         moving_axes=tuple(i - 1 for i in args.axes), load_nm=args.load_nm,
                         center=None if args.center_deg is None else list(map(math.radians, args.center_deg)),
                         quantized=args.quantized, gap_at_s=args.gap_at, gap_duration_s=args.gap_duration)
    except (ValueError, OSError, RuntimeError) as error:
        parser.error(str(error))
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
