"""Single-owner, explicitly selected hardware sessions for the local dashboard.

Serving and construction remain offline. Every start reverifies the profile and
binding. Motion applies the selected startup policy before motor enabling.
"""

import threading

from .button_board import ButtonBoard
from .config import Profile, SDKMotorRangeError, native_button_startup_required, native_motor_range_mismatches


class InspectionConnection:
    def __init__(self, profile, binding, dashboard, *, button_settings=None):
        self.profile, self.binding, self.dashboard = profile, binding, dashboard
        self.lock = threading.RLock()
        self.worker = self.observer = None
        self.cancel = threading.Event()
        self.state, self.error, self.closed = "idle", None, False
        self.mode = "inspect"
        self.startup_pose = "home"
        self.motion_blocked = False
        self.error_code = self.error_interface = self.error_detail = None
        self.error_diagnostics = None
        self._baseline_recapture_status = dict(state="idle", reason="not_requested")
        self._can_recapture_baseline = False
        self._diagnostic_hold_status = dict(state="inactive", reason="not_requested", arm_target_sdk_rad=None)
        self.threshold_mode = (getattr(profile, "experimental_damping", None) or {}).get(
            "threshold_mode", "startup_reference",
        )
        self.dynamics_observer = (getattr(profile, "experimental_damping", None) or {}).get(
            "dynamics_observer", "filtered_acceleration",
        )
        self.native_button_startup_required = native_button_startup_required(
            getattr(profile, "experimental_damping", None) or {},
        )
        self.button_board = ButtonBoard(profile, button_settings)
        self.publish("connection_idle", clear=True)

    def publish(self, status, *, clear=False):
        state = {} if clear else self.dashboard.snapshot()
        state.update(
            status=status,
            mode=self.mode,
            error=self.error,
            error_code=self.error_code,
            error_interface=self.error_interface,
            error_detail=self.error_detail,
            error_diagnostics=self.error_diagnostics,
            leader_controlled=False,
            leader_output_state="unknown",
            residual_verified=False,
            baseline_eligible=False,
            requested_mw=[None] * 7,
            predicted_mw=[None] * 7,
            hold_requested=[None] * 7,
        )
        self.dashboard.publish(**state)

    def status(self):
        with self.lock:
            running = self.worker is not None and self.worker.is_alive()
            mismatch = native_motor_range_mismatches(self.profile)
            motion_modes = ("follow", "monitor", "run") + (
                ("experiment",) if getattr(self.profile, "experimental_damping", None) else ()
            )
            blocked = {"run": "force_profile_unreviewed"} if "run" not in self.available_modes() else {}
            if mismatch:
                blocked.update({mode: "sdk_motor_range_mismatch" for mode in motion_modes})
            if self.motion_blocked:
                blocked.update({mode: "sdk_cleanup_failed" for mode in motion_modes})
            recapture_active = (
                running and self.state == "active" and self.mode == "experiment"
                and not self.closed and not self.cancel.is_set()
                and self.threshold_mode != "fixed"
            )
            result = dict(
                state=self.state,
                mode=self.mode,
                startup_pose=self.startup_pose,
                startup_pose_options=["home", "current_aligned", "current_relative", "leader_target"] if getattr(self.profile, "engineering", False) else ["home"],
                available_modes=self.available_modes(),
                blocked_modes=blocked,
                sdk_motor_range_mismatches=mismatch,
                error=self.error,
                error_code=self.error_code,
                error_interface=self.error_interface,
                error_detail=self.error_detail,
                error_diagnostics=self.error_diagnostics,
                can_start=not running and not self.closed,
                can_stop=running and self.state != "stopping",
                can_recapture_baseline=bool(recapture_active and self._can_recapture_baseline),
                threshold_mode=self.threshold_mode,
                fixed_threshold_trial_axes=list(getattr(self.profile, "fixed_threshold_trial_axes", (False,) * 7)),
                dynamics_observer=self.dynamics_observer,
                native_button_startup_required=self.native_button_startup_required,
                baseline_recapture=dict(self._baseline_recapture_status, threshold_mode=self.threshold_mode),
                diagnostic_target_hold=dict(self._diagnostic_hold_status),
                button_board=dict(**self.button_board.get(), can_change=self._can_change_button()),
            )
        # Session readiness is published as primitives. Even a caller holding
        # an outer connection RLock never acquires a Session/transport lock.
        return result

    def request_baseline_recapture(self):
        from .runtime import BaselineRecaptureError

        with self.lock:
            if self.threshold_mode == "fixed":
                raise BaselineRecaptureError("fixed_threshold_baseline_not_used")
            if (
                self.closed or self.cancel.is_set() or self.state != "active" or self.mode != "experiment"
                or self.worker is None or not self.worker.is_alive() or self.observer is None
                or not callable(getattr(self.observer, "request_baseline_recapture", None))
            ):
                raise BaselineRecaptureError("active_experiment_required")
            session = self.observer
        queued = session.request_baseline_recapture()
        with self.lock:
            if (
                self.closed or self.cancel.is_set() or self.state != "active" or self.mode != "experiment"
                or self.observer is not session or self.worker is None or not self.worker.is_alive()
            ):
                raise BaselineRecaptureError("active_experiment_required")
            self._baseline_recapture_status = dict(queued)
            self._can_recapture_baseline = False
        return self.status()

    def request_diagnostic_hold(self, enabled):
        from .runtime import DiagnosticHoldError

        if type(enabled) is not bool:
            raise ValueError("Diagnostic target hold requires a boolean enabled setting")
        with self.lock:
            if (
                self.closed or self.cancel.is_set() or self.state != "active" or self.mode != "experiment"
                or self.threshold_mode != "fixed"
                or self.worker is None or not self.worker.is_alive() or self.observer is None
                or not callable(getattr(self.observer, "request_diagnostic_hold", None))
            ):
                raise DiagnosticHoldError("active_fixed_experiment_required")
            session = self.observer
            previous_status = self._diagnostic_hold_status
        # A Session may publish while holding its own diagnostic lock. Never
        # acquire that lock while holding the connection/publication lock.
        queued = session.request_diagnostic_hold(enabled)
        with self.lock:
            if (
                self.closed or self.cancel.is_set() or self.state != "active"
                or self.observer is not session or self.worker is None or not self.worker.is_alive()
            ):
                raise DiagnosticHoldError("active_fixed_experiment_required")
            if self._diagnostic_hold_status is previous_status:
                self._diagnostic_hold_status = dict(queued)
        return self.status()

    def _can_change_button(self):
        return (
            not self.closed
            and self.state not in ("starting", "active", "stopping")
            and not (self.worker is not None and self.worker.is_alive())
        )

    def set_button_board(self, enabled):
        with self.lock:
            if not self._can_change_button():
                raise RuntimeError("Stop the hardware session completely before changing the button board setting")
            self.button_board.set(enabled)
        return self.status()

    def tuning_status(self):
        from .tuning import describe

        with self.lock:
            editable = self.state in ("idle", "stopped", "error") and self._can_change_button()
            return describe(self.profile, editable=editable, reason="ready" if editable else "session_running")

    def update_tuning(self, payload):
        from .tuning import TuningConflict, describe, save_tuning

        # The same lock owns starts and parameter writes. A stopped/error label
        # alone is insufficient while the old worker is still cleaning up.
        with self.lock:
            if self.state not in ("idle", "stopped", "error") or not self._can_change_button():
                raise TuningConflict("session_running", "Stop the hardware session before saving parameters")
            profile = save_tuning(self.profile, self.binding, payload)
            self.profile = self.dashboard.profile = profile
            return describe(profile, editable=True, reason="ready")

    def available_modes(self):
        if self.motion_blocked or native_motor_range_mismatches(self.profile):
            return ["inspect"]
        modes = ["inspect", "follow", "monitor"]
        if getattr(self.profile, "experimental_damping", None):
            modes.append("experiment")
        if getattr(self.profile, "engineering", False):
            allowed = self.profile.commissioning["allowed_modes"]
            return [mode for mode in modes if mode in allowed]
        if getattr(self.profile, "mass_confirmed", False):
            modes.append("run")
        return modes

    def request(self, action, mode="inspect", *, startup_pose="home"):
        if action not in ("start", "stop"):
            raise ValueError("Only explicit session start/stop is supported")
        if startup_pose not in ("home", "current_aligned", "current_relative", "leader_target"):
            raise ValueError("Unknown startup pose strategy")
        if startup_pose != "home" and (
            action != "start" or mode not in ("follow", "monitor", "experiment") or not getattr(self.profile, "engineering", False)
        ):
            raise ValueError("Alternative startup strategies are limited to engineering follow/monitor sessions")
        if action == "start" and mode not in self.available_modes():
            if self.motion_blocked:
                raise RuntimeError("SDK cleanup failed; actuator state is unconfirmed. Further motion is blocked")
            mismatch = native_motor_range_mismatches(self.profile)
            if mismatch:
                raise SDKMotorRangeError(mismatch)
            raise ValueError("Requested mode is unavailable; force output requires a reviewed profile")
        with self.lock:
            if self.closed:
                raise RuntimeError("Dashboard connection is closed")
            if action == "stop":
                if self.worker is not None and self.worker.is_alive():
                    self.cancel.set()
                    self.state = "stopping"
                    self.publish("inspection_stopping" if self.mode == "inspect" else "stopped")
            else:
                if self.worker is not None and self.worker.is_alive():
                    raise RuntimeError("A hardware session is already running; stop it before switching modes")
                self.cancel = threading.Event()
                self.mode = mode
                self.startup_pose = startup_pose
                self.error, self.state = None, "starting"
                self.error_code = self.error_interface = self.error_detail = None
                self.error_diagnostics = None
                self._baseline_recapture_status = dict(state="idle", reason="not_requested")
                self._can_recapture_baseline = False
                self._diagnostic_hold_status = dict(state="inactive", reason="not_requested", arm_target_sdk_rad=None)
                self.button_board.record(None)
                self.publish("inspection_waiting" if mode == "inspect" else "starting", clear=True)
                # Native motion/cleanup cannot be interrupted safely. A pending
                # motion owner must survive main-thread shutdown until it returns.
                self.worker = threading.Thread(target=self._run, name="lumos-web-session", daemon=mode == "inspect")
                self.worker.start()
        return self.status()

    def _run(self):
        from .inspection import Inspection
        from .motion import ConnectionCancelled, check_cancelled, create_session, preflight_session_pose
        from .runtime import SessionCancelled, SocketCANError, session_lock, validate_socketcan

        try:
            # Recheck files on every explicit attempt; serving a page cannot
            # authorize a stale profile/binding after local edits.
            profile = Profile(self.profile.path, purpose=self.mode)
            profile.verify(self.binding)
            interface = profile.session["robot"].get("can_interface", "can0")
            port = profile.session["teleop"].get("port", "/dev/ttyUSB0")
            with session_lock(interface, port):
                validate_socketcan(interface, profile.guards["can_bitrate"])
                check_cancelled(self.cancel)
                self.dashboard.profile = profile
                self.dashboard.read_only = self.mode == "inspect"
                if self.mode != "inspect":
                    self._run_motion(profile, create_session, preflight_session_pose, check_cancelled)
                    return
                with self.lock:
                    if self.cancel.is_set():
                        return
                    self.observer = Inspection(profile, dashboard=self.dashboard)
                    self.observer.stop = self.cancel
                    self.state = "active"
                self.observer.run()
        except (ConnectionCancelled, SessionCancelled):
            pass
        except Exception as exc:
            with self.lock:
                self.error, self.state = str(exc), "error"
                self.error_diagnostics = getattr(exc, "diagnostics", None)
                display_pose = getattr(exc, "display_pose", None)
                if isinstance(display_pose, dict):
                    self.dashboard.remember_pose(**display_pose)
                if getattr(exc, "code", None) == "sdk_cleanup_failed":
                    self.motion_blocked = True
                if isinstance(exc, SocketCANError) or getattr(exc, "code", None) in (
                    "startup_pose_mismatch", "sdk_cleanup_failed", "button_board_no_reply",
                    "gripper_motor_range", "gripper_motor_velocity",
                    "button_board_command_incomplete",
                    "native_button_force_unreviewed",
                    "sdk_motor_range_mismatch",
                ):
                    self.error_code = exc.code
                    self.error_interface = getattr(exc, "interface", None)
                    self.error_detail = getattr(exc, "detail", None)
                if self.error_code in ("button_board_no_reply", "button_board_command_incomplete"):
                    self.button_board.record(False)
            self.publish("inspection_error" if self.mode == "inspect" else "stopped")
        finally:
            with self.lock:
                self.observer = None
                self._diagnostic_hold_status = dict(state="inactive", reason="session_stopped", arm_target_sdk_rad=None)
                if self.state != "error":
                    self.state = "stopped"
                    self.publish("inspection_stopped" if self.mode == "inspect" else "stopped")

    def _run_motion(self, profile, create_session, preflight_session_pose, check_cancelled):
        connection = self

        class Publication:
            def button_status(self, verified):
                with connection.lock:
                    connection.button_board.record(verified)

            def publish(self, **state):
                with connection.lock:
                    recapture = state.get("baseline_recapture")
                    if isinstance(recapture, dict):
                        connection._baseline_recapture_status = dict(recapture)
                    connection._can_recapture_baseline = state.get("can_recapture_baseline") is True
                    diagnostic_hold = state.get("diagnostic_target_hold")
                    if isinstance(diagnostic_hold, dict):
                        connection._diagnostic_hold_status = dict(diagnostic_hold)
                    if state.get("status") in ("active", "leader_gap"):
                        if connection.cancel.is_set():
                            state.update(status="stopped", requested_mw=[None] * 7, hold_requested=[None] * 7)
                        else:
                            connection.state = "active"
                    elif str(state.get("status", "")).startswith(("stopped", "leader_release_failed")):
                        connection.state = "stopping"
                    connection.dashboard.publish(**state)

        options = {
            "button_enabled": self.button_board.enabled,
            "button_wait_until_cancel": True,
        }
        if self.startup_pose != "home":
            options["startup_pose"] = self.startup_pose
        session = create_session(
            profile, self.dashboard.caps, Publication(), self.cancel, self.mode,
            **options,
        )
        with self.lock:
            self.observer = session
        if self.startup_pose in ("current_aligned", "current_relative", "leader_target"):
            session.before_enable = lambda transport: preflight_session_pose(
                profile, self.cancel, transport, robot=session.robot,
            )
        else:
            session.before_enable = lambda transport: preflight_session_pose(profile, self.cancel, transport)
        check_cancelled(self.cancel)
        session.run()

    def close(self):
        with self.lock:
            self.closed = True
            self.cancel.set()
            worker = self.worker
        if worker is not None:
            worker.join(timeout=3)
            if worker.is_alive():
                raise RuntimeError("Hardware worker has not stopped; resource lock remains held")
