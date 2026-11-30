"""Bound, stopped-session parameter editing. No device imports or runtime data."""

import json
import math
import os
import tempfile
from copy import deepcopy
from pathlib import Path

from .config import DEFAULT_GRIPPER_MAX_SPEED_MM_S, Profile, digest, experimental_observer, read_json
from .pairing import LEADER_STARTUP_DEFAULTS

POLICY_FIELDS = (
    "deadzone_nm", "velocity_margin", "acceleration_margin", "full_scale_nm",
    "filter_s", "acceleration_filter_s", "confirm_s", "release_s", "rise_mw_s", "fall_mw_s",
)
TELEOP_PATHS = {
    "max_speed_deg_per_sec": ("robot", "max_speed_deg_per_sec"),
    "max_target_step_deg": ("robot", "max_target_step_deg"),
    "gripper_max_speed_mm_s": ("robot", "gripper_max_speed_mm_s"),
    "filter_min_cutoff_hz": ("teleop", "filter_min_cutoff_hz"),
    "filter_beta": ("teleop", "filter_beta"),
    "control_rate_hz": ("fps",),
    "status_rate_hz": ("status_rate_hz",),
}
TELEOP_DEFAULTS = dict(
    max_speed_deg_per_sec=50.0, max_target_step_deg=2.0,
    gripper_max_speed_mm_s=DEFAULT_GRIPPER_MAX_SPEED_MM_S,
    filter_min_cutoff_hz=5.0, filter_beta=0.15, control_rate_hz=30, status_rate_hz=5.0,
)


class TuningConflict(RuntimeError):
    def __init__(self, code, message):
        self.code = code
        super().__init__(message)


def _field(key, zh, en, unit, low, high, step, **extra):
    return dict(
        key=key, label_zh=zh, label_en=en, unit=unit, min=low, max=high,
        step=step if key == "control_rate_hz" else "any", **extra,
    )


def _gap(profile, fps):
    return min(min(axis["max_age_s"] for axis in profile.axes), max(0.05, 3 / fps))


def teleop_schema(profile):
    # Editing the rate must not widen the existing observer's implicit gap guard.
    current_fps = profile.session.get("fps", 30)
    old_gap = _gap(profile, current_fps)
    options = profile.experimental_damping or {}
    aligned = experimental_observer(options) == "aligned_rnea"
    rates = [
        fps for fps in range(1, 101)
        if 1 / fps + profile.guards["leader_query_s"] < profile.guards["cycle_timeout_s"]
        and _gap(profile, fps) <= old_gap
        and (not aligned or 2 / fps < min(axis["max_age_s"] for axis in profile.axes[:6]))
    ]
    minimum_rate = min(rates) if rates else 100
    speed_limit = min(100.0, math.degrees(min(axis["max_velocity"] for axis in profile.axes[:6])) / 2)
    return [
        _field("max_speed_deg_per_sec", "跟随速度上限", "Following speed limit", "°/s", 1, speed_limit, 1),
        _field("max_target_step_deg", "单次目标步长", "Target step limit", "°", 0.1, 2, 0.1),
        _field("gripper_max_speed_mm_s", "夹爪速度上限", "Gripper speed limit", "mm/s", 1, 80, 1),
        _field("filter_min_cutoff_hz", "滤波截止频率", "Filter min cutoff", "Hz", 0.01, 100, 0.01),
        _field("filter_beta", "滤波 β", "Filter β", "", 0, 10, 0.01),
        _field("control_rate_hz", "控制频率", "Control rate", "Hz", minimum_rate, 100, 1),
        _field("status_rate_hz", "状态频率", "Status rate", "Hz", 1, 20, 1),
    ]


def policy_schema():
    return [
        _field("deadzone_nm", "固定死区", "Deadzone", "N·m", 0, 56, 0.01),
        _field("velocity_margin", "速度余量", "Velocity margin", "N·m·s/rad", 0, 100, 0.01,
               unit_gripper="N·m·s/opening"),
        _field("acceleration_margin", "加速度余量", "Acceleration margin", "N·m·s²/rad", 0, 100, 0.01,
               unit_gripper="N·m·s²/opening"),
        _field("full_scale_nm", "满量程增量", "Full-scale span", "N·m", 0.001, 56, 0.01),
        _field("filter_s", "剩余力矩滤波", "Residual filter", "s", 0.001, 5, 0.001),
        _field("acceleration_filter_s", "加速度滤波", "Acceleration filter", "s", 0.001, 5, 0.001),
        _field("confirm_s", "负载确认", "Load confirmation", "s", 0.001, 5, 0.001),
        _field("release_s", "释放确认", "Release confirmation", "s", 0.001, 5, 0.001),
        _field("rise_mw_s", "功率上升速率", "Power rise rate", "mW/s", 1, 150000, 1),
        _field("fall_mw_s", "功率下降速率", "Power fall rate", "mW/s", 1, 150000, 1),
    ]


def describe(profile, *, editable=False, reason="unavailable"):
    if not (
        isinstance(profile, Profile) and profile.engineering
        and isinstance(getattr(profile, "session", None), dict)
        and len(getattr(profile, "policy", ())) == 7
    ):
        return dict(editable=False, reason="unavailable", teleop={}, directions=[], policy=[],
                    teleop_schema=[], policy_schema=[])
    teleop = {}
    for key, path in TELEOP_PATHS.items():
        section = profile.session
        for part in path[:-1]:
            section = section.get(part, {})
        teleop[key] = section.get(path[-1], TELEOP_DEFAULTS[key])
    return dict(
        editable=editable, reason=reason, teleop=teleop,
        directions=list(profile.session["teleop"].get("signs", LEADER_STARTUP_DEFAULTS["signs"])),
        policy=[{key: axis[key] for key in POLICY_FIELDS} for axis in profile.policy],
        teleop_schema=teleop_schema(profile), policy_schema=policy_schema(),
    )


def _validate_fields(values, schema, label):
    if not isinstance(values, dict) or set(values) != {field["key"] for field in schema}:
        raise ValueError(f"{label}: unexpected or missing parameters")
    for field in schema:
        value = values[field["key"]]
        if (
            type(value) not in (int, float)
            or not field["min"] <= value <= field["max"]
            or not math.isfinite(value)
        ):
            raise ValueError(f"{label}.{field['key']}: expected a finite number in [{field['min']}, {field['max']}]")
        if field["key"] == "control_rate_hz" and type(value) is not int:
            raise ValueError("control_rate_hz must be an integer")


def _validate_directions(values):
    if (
        not isinstance(values, list) or len(values) != 6
        or any(type(value) not in (int, float) or value not in (-1, 1) for value in values)
    ):
        raise ValueError("directions must contain six numeric values, each -1 or 1")


def _trial_changes(data, original, changed):
    """Edits cannot retain a measured claim or expand output eligibility."""
    if not changed or (original.experimental_damping or {}).get("threshold_mode") != "fixed":
        return
    commissioning = data["commissioning"]
    ready = {i for i, flag in enumerate(original.fixed_threshold_ready_axes) if flag}
    trial = {i for i, flag in enumerate(original.fixed_threshold_trial_axes) if flag}
    moved = ready.intersection(changed)
    ready -= changed
    if not changed.intersection(trial | moved):
        return
    if moved:
        commissioning["fixed_threshold_status"] = "partially_measured" if ready else "not_measured"
        if ready:
            review = commissioning["fixed_threshold_review"]
            review["axes"] = sorted(ready)
        else:
            commissioning.pop("fixed_threshold_review", None)
    commissioning["experimental_damping"]["operator_unmeasured_trial"] = dict(
        authorized=True, axes=sorted(trial | moved),
        basis="Operator-selected current web parameters for previously permitted trial axes. "
              "Edits do not establish hardware validation. 网页手动参数属于试用，未经重新实机验收。",
    )


def _json_bytes(value):
    return (json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + "\n").encode()


def _temporary(path, data):
    handle, name = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=path.parent)
    temporary = Path(name)
    try:
        with os.fdopen(handle, "wb") as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
    except BaseException:
        temporary.unlink(missing_ok=True)
        raise
    return temporary


def _atomic_write(path, data):
    temporary = _temporary(path, data)
    try:
        os.replace(temporary, path)
    finally:
        temporary.unlink(missing_ok=True)


def save_tuning(profile, binding, payload):
    """Caller holds the session-start lock until the transaction completes."""
    if not getattr(profile, "engineering", False):
        raise TuningConflict("tuning_unavailable", "This profile does not support web tuning")
    if not isinstance(payload, dict) or set(payload) not in (
        {"teleop", "policy"}, {"teleop", "policy", "directions"},
    ):
        raise ValueError("Expected teleop and policy settings, with optional directions")
    # Do not rebind unrelated local changes under cover of a parameter edit.
    original = Profile(profile.path, purpose="inspect")
    try:
        original.verify(binding)
    except ValueError as error:
        raise TuningConflict("binding_changed", "Binding changed; parameters were not saved") from error
    before_binding = original.binding()
    teleop = payload["teleop"]
    if isinstance(teleop, dict) and "gripper_max_speed_mm_s" not in teleop:
        # Older pages still send the original six fields. Preserve the current
        # gripper setting while keeping every original field mandatory.
        teleop = dict(teleop, gripper_max_speed_mm_s=original.session["robot"].get(
            "gripper_max_speed_mm_s", TELEOP_DEFAULTS["gripper_max_speed_mm_s"],
        ))
    _validate_fields(teleop, teleop_schema(original), "teleop")
    if "directions" in payload:
        _validate_directions(payload["directions"])
    policies = payload["policy"]
    if not isinstance(policies, list) or len(policies) != 7:
        raise ValueError("policy requires seven axes")
    for index, values in enumerate(policies):
        _validate_fields(values, policy_schema(), f"policy {index + 1}")
    session_path, profile_path, binding_path = original.paths["session_file"], original.path, Path(binding)
    if len({session_path.resolve(), profile_path.resolve(), binding_path.resolve()}) != 3:
        raise ValueError("Profile, session and binding must be separate files")
    backups = {path: path.read_bytes() for path in (session_path, profile_path, binding_path)}
    for path in (session_path, profile_path):
        if digest(backups[path]) != before_binding["files"][str(path)]:
            raise TuningConflict("binding_changed", "Configuration changed; parameters were not saved")
    if read_json(binding_path) != before_binding:
        raise TuningConflict("binding_changed", "Binding changed; parameters were not saved")
    session, data = json.loads(backups[session_path]), deepcopy(original.data)
    for key, path in TELEOP_PATHS.items():
        target = session
        for part in path[:-1]:
            target = target[part]
        target[path[-1]] = teleop[key]
    if "directions" in payload:
        session["teleop"]["signs"] = [int(value) for value in payload["directions"]]
    changed = set()
    for index, values in enumerate(policies):
        if any(original.policy[index][key] != value for key, value in values.items()):
            changed.add(index)
        data["policy"][index].update(values)
    _trial_changes(data, original, changed)
    if session == json.loads(backups[session_path]) and data == original.data:
        return original
    # Validate complete drafts in the same directories so relative paths retain
    # their meaning. Draft bindings are never used to authorize the real files.
    drafts = []
    try:
        session_draft = _temporary(session_path, _json_bytes(session))
        drafts.append(session_draft)
        candidate = deepcopy(data)
        candidate["session_file"] = str(session_draft)
        profile_draft = _temporary(profile_path, _json_bytes(candidate))
        drafts.append(profile_draft)
        Profile(profile_draft, purpose="inspect")
    finally:
        for path in drafts:
            path.unlink(missing_ok=True)
    written = []
    try:
        for path, content in ((session_path, _json_bytes(session)), (profile_path, _json_bytes(data))):
            if path.read_bytes() != backups[path]:
                raise TuningConflict("binding_changed", "Configuration changed during save")
            _atomic_write(path, content)
            written.append(path)
        updated = Profile(profile_path, purpose="inspect")
        new_binding = updated.binding()
        unchanged_files = set(before_binding["files"]) - {str(session_path), str(profile_path)}
        if (
            new_binding["implementation"] != before_binding["implementation"]
            or set(new_binding["files"]) != set(before_binding["files"])
            or any(new_binding["files"][key] != before_binding["files"][key] for key in unchanged_files)
            or binding_path.read_bytes() != backups[binding_path]
        ):
            raise TuningConflict("binding_changed", "A bound resource changed during save")
        _atomic_write(binding_path, _json_bytes(new_binding))
        written.append(binding_path)
        committed = Profile(profile_path, purpose="inspect")
        committed.verify(binding_path)
        return committed
    except BaseException:
        # Rollback copies live only in RAM. A process crash fails the next binding
        # check closed; there is no on-disk parameter history or auto-recovery.
        for path in reversed(written):
            _atomic_write(path, backups[path])
        raise
