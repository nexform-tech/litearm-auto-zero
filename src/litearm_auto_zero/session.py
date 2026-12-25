"""High-level zeroing session for Studio, CLIs and other host programs."""

from __future__ import annotations

import threading
import time
from typing import Callable

from .bus import ArmBus, auto_clear_before_safety
from .constants import (
    ALL_IDS,
    DEFAULT_AXES,
    DEFAULT_MODELS,
    FEEDBACK_TIMEOUT,
    FW_MIN_VERSION,
    HOLD_GAIN,
    JOG_DEADMAN,
    JOG_LEAD,
    JOG_STOP_DELAY,
    STOPS,
    VERIFY_TOL,
)
from .errors import (
    ArmEnabledError,
    PreflightError,
    ZeroingCancelled,
    ZeroingError,
)
from .link import FirmwareLink, _fmt_exc, read_states
from .motion import run_axis, set_zero_and_save
from .types import AxisResult, ZeroingEvent, ZeroingOptions, parse_axes


class ZeroingSession:
    """One joint-zeroing session bound to an existing or newly opened arm.

    The session owns the RAM soft-limit widening and the 50 Hz MIT hold stream.
    It never owns the caller's ``litearm.Arm``: ``close()`` restores the limits
    and stops sending, but only closes an arm it opened itself.

    Usage::

        session = ZeroingSession(arm, options=..., on_event=callback)
        session.open(disable_if_enabled=True)
        results = session.auto_zero()          # leaves the arm holding
        session.disable()                      # confirm the arm is supported
        session.close()
    """

    def __init__(self, arm=None, *, port=None, options=None, stop_event=None,
                 on_event: Callable[[ZeroingEvent], None] | None = None,
                 ui=None, log: Callable[[str, str], None] | None = None,
                 min_firmware=FW_MIN_VERSION, models=None):
        if arm is not None and port is not None:
            raise ValueError("pass either arm or port, not both")
        self.arm = arm
        self.port = port
        self.options = ZeroingOptions.from_namespace(options)
        self.stop_event = stop_event if stop_event is not None else threading.Event()
        self.on_event = on_event
        self.ui = ui
        self._log = log or (lambda _text, _level="INFO": None)
        self.min_firmware = tuple(min_firmware)
        self.models = dict(models or DEFAULT_MODELS)
        self.link = FirmwareLink(port=port, arm=arm,
                                 min_firmware=self.min_firmware, log=self._log)
        self.bus: ArmBus | None = None
        self.results: list[AxisResult] = []
        self._opened = False
        self._manual_axis: int | None = None
        self._jog_dir = 0
        self._jog_speed = self.options.v_seek
        self._jog_stamp = 0.0
        self._jog_active = False
        self._jog_target = 0.0
        self._jog_stop_since: float | None = None
        self._last_tick = 0.0

    # ── 生命周期 ──
    def open(self, *, disable_if_enabled=False, takeover=False):
        """Connect (if needed), widen limits, clear faults and lock the pose.

        Raises ``FirmwareTooOldError``, ``ArmEnabledError``, ``PreflightError``
        or ``ZeroingError`` before any motion. The arm is left disabled until
        ``auto_zero()`` / ``manual_begin()`` enables it.
        """
        if self._opened:
            return self
        self.link.open()
        try:
            self.bus = ArmBus(
                self.link, list(ALL_IDS), self.models, self.options.hz,
                stop_event=self.stop_event, ui=self.ui, log=self._log,
                on_event=self.on_event)
            states = read_states(self.link, list(ALL_IDS), self.models,
                                 self.options.timeout, retries=4)
            missing = [i for i in ALL_IDS if i not in states]
            if missing:
                names = ", ".join(f"J{i}" for i in missing)
                raise ZeroingError(
                    "feedback_missing",
                    f"no state from {names}; check motor power, E-stop and wiring")
            self.bus.adopt_states(states)
            self.bus.poll(0.1)
            enabled = [i for i in ALL_IDS if self.bus.err.get(i) == 0x1]
            if enabled:
                if takeover:
                    self.bus.log(
                        f"整臂已使能（{', '.join(f'J{i}' for i in enabled)}），"
                        f"--takeover：直接以保持帧接管。", "WARN")
                elif not disable_if_enabled:
                    raise ArmEnabledError(enabled)
                else:
                    self.bus.log(
                        f"检测到已使能轴：{', '.join(f'J{i}' for i in enabled)}"
                        f"（err=1）。本工具需要整臂失能后才能开始。", "WARN")
                    self.bus.disable_all()
                    time.sleep(0.3)
                    self.bus.poll(0.1)
                    still = [i for i in ALL_IDS if self.bus.err.get(i) == 0x1]
                    if still:
                        raise ZeroingError(
                            "disable_failed",
                            "still enabled: " + ", ".join(f"J{i}" for i in still))
                    self.bus.log("整臂已失能，继续流程。", "OK")
                    states = read_states(self.link, list(ALL_IDS), self.models,
                                         self.options.timeout, retries=3)
                    if len(states) < len(ALL_IDS):
                        raise ZeroingError("feedback_missing",
                                           "state read incomplete after disable")
                    self.bus.adopt_states(states)
                    self.bus.poll(0.1)
            bad = auto_clear_before_safety(self.bus, states, list(ALL_IDS))
            if bad and not takeover:
                raise PreflightError(bad)
            if bad:
                self.bus.log(
                    "--takeover：带故障轴不先失能，直接发保持帧接管；"
                    "请确认 STM32 固件/其它上位机未在控制总线。", "WARN")
            self.bus.latch_hold()
            self._opened = True
            self.bus.emit("phase", phase="opened")
            return self
        except Exception:
            if self.bus is not None:
                try:
                    self.bus.stop()
                except Exception:
                    pass
            try:
                self.link.close()
            except Exception:
                pass
            self.bus = None
            self._opened = False
            raise

    def close(self):
        """Stop the hold stream, disable if still held, and restore soft limits."""
        if self.bus is not None:
            try:
                if self.bus.controlling:
                    self.bus.disable_all()
                    self.bus.emit("phase", phase="disabled")
                self.bus.stop()
                self.bus.emit("phase", phase="closed")
            finally:
                self.bus = None
        self._manual_axis = None
        self._jog_active = False
        self._jog_dir = 0
        try:
            self.link.close()
        finally:
            self._opened = False

    def __enter__(self):
        return self.open()

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False

    def _require_open(self):
        if not self._opened or self.bus is None:
            raise ZeroingError("not_open", "call open() first")
        self.bus.check_stop()

    def _ensure_holding(self):
        self._require_open()
        if not self.bus.controlling:
            if not self.bus.ensure_enabled():
                raise ZeroingError("enable_failed",
                                   "arm did not reach the enabled hold state")
            self.bus.emit("phase", phase="holding")

    # ── 自动标零 ──
    def auto_zero(self, axes=None, options=None):
        """Run auto zeroing for ``axes`` (default J7→J1) and leave the arm held."""
        opts = (ZeroingOptions.from_namespace(options)
                if options is not None else self.options)
        axes_list = parse_axes(axes=axes) if axes is not None else list(DEFAULT_AXES)
        self._ensure_holding()
        results = []
        for index, axis in enumerate(axes_list, 1):
            self._require_open()
            self.bus.last_axis_event = None
            self.bus.emit("axis_start", phase="start", axis=axis,
                          index=index, total=len(axes_list))
            try:
                rc = run_axis(self.bus, axis, opts)
            except ZeroingCancelled:
                self.results = results
                raise
            except Exception as exc:            # noqa: BLE001
                event = self.bus.last_axis_event
                if event is None or event.axis != axis:
                    code = "error"
                else:
                    code = event.code or "error"
                results.append(AxisResult(
                    axis, "failed", code=code, detail=str(exc)))
                break
            event = self.bus.last_axis_event
            if event is None or event.axis != axis:
                event = None
            code = event.code if event is not None else None
            if code == "ok":
                status = "written"
            elif code == "seek_only":
                status = "seek_only"
            elif code == "verify_failed":
                status = "verify_failed"
            else:
                status = "failed"
            results.append(AxisResult(
                axis, status, q_after=event.q if event else None,
                code=code, detail=event.detail if event else None))
            if rc == 2:
                break
        self.results = results
        self.bus.emit("done", phase="done", total=len(axes_list))
        return results

    # ── 手动标零 ──
    def manual_begin(self, axis):
        """Hold the arm, release only ``axis``, and prepare for jog/write."""
        axis = int(axis)
        if axis not in ALL_IDS:
            raise ValueError(f"invalid joint number: {axis}")
        self._ensure_holding()
        bus = self.bus
        bad = [i for i in bus.ids if i != axis and bus.err.get(i) != 0x1]
        if bad:
            raise ZeroingError(
                "not_enabled",
                "other axes are not enabled: " + ", ".join(f"J{i}" for i in bad),
                axis=axis)
        bus.hold_except(axis, seconds=0.2)
        bus.disable_axis(axis)
        self._manual_axis = axis
        self._jog_dir = 0
        self._jog_active = False
        self._jog_target = 0.0
        self._jog_stop_since = None
        self._jog_stamp = 0.0
        self._last_tick = time.monotonic()
        bus.log(f"J{axis} 已失能（仅 J{axis}；其余 6 轴保持使能持位）。", "WARN")
        bus.emit("manual_released", phase="manual", axis=axis)
        return axis

    def manual_set_jog(self, direction, *, speed=None):
        """Set jog direction (+1/-1/0). Call at least every JOG_DEADMAN."""
        if self._manual_axis is None:
            return
        direction = 0 if not direction else (1 if direction > 0 else -1)
        self._jog_dir = direction
        self._jog_stamp = time.monotonic()
        if speed is not None:
            self._jog_speed = float(speed)

    def _stop_jog(self):
        axis = self._manual_axis
        bus = self.bus
        if axis is None or bus is None:
            return True
        bus.disable_axis(axis)
        deadline = time.monotonic() + 0.2
        while time.monotonic() < deadline:
            bus.check_stop()
            bus.poll(0)
            for esc in bus.ids:
                if esc == axis:
                    continue
                hkp, hkd = HOLD_GAIN[esc]
                bus.send_mit(esc, bus.hold_targets.get(esc, bus.q.get(esc, 0.0)),
                             0.0, hkp, hkd, 0.0)
            if bus.err.get(axis) in (0x0, 0xD):
                break
            time.sleep(0.005)
        self._jog_active = False
        return bus.err.get(axis) in (0x0, 0xD)

    def manual_tick(self):
        """Advance the manual hold/jog loop; call at ~50-100 Hz from the host."""
        if self._manual_axis is None or self.bus is None:
            return
        axis = self._manual_axis
        bus = self.bus
        bus.check_stop()
        now = time.monotonic()
        dt = min(max(now - self._last_tick, 0.0), 0.05)
        self._last_tick = now
        bus.poll(0)
        direction = self._jog_dir
        if direction and now - self._jog_stamp > JOG_DEADMAN:
            direction = 0
        if direction:
            self._jog_stop_since = None
            if not self._jog_active:
                bus.hold_targets[axis] = bus.q.get(axis, 0.0)
                try:
                    ok = bus.enable_axis(axis)
                except Exception as exc:        # noqa: BLE001
                    bus.log(f"J{axis} 点动使能失败：{_fmt_exc(exc)}", "ERROR")
                    ok = False
                if not ok:
                    bus.log(f"J{axis} 点动使能失败", "ERROR")
                    self._jog_dir = 0
                    direction = 0
                else:
                    self._jog_active = True
                    self._jog_target = bus.q.get(axis, 0.0)
            if self._jog_active and direction:
                q_now = bus.q.get(axis, self._jog_target)
                self._jog_target += direction * self._jog_speed * dt
                if abs(self._jog_target - q_now) > JOG_LEAD:
                    self._jog_target = q_now + direction * JOG_LEAD
                lo, hi = STOPS[axis]
                self._jog_target = max(lo, min(hi, self._jog_target))
                kp, kd = HOLD_GAIN[axis]
                bus.send_mit(axis, self._jog_target, 0.0, kp, kd, 0.0)
                if (bus.err.get(axis) != 0x1
                        or now - bus.t_rx.get(axis, 0.0) > FEEDBACK_TIMEOUT):
                    bus.log(f"J{axis} 点动中反馈/故障，停止", "ERROR")
                    self._stop_jog()
                    self._jog_dir = 0
        elif self._jog_active:
            if self._jog_stop_since is None:
                self._jog_stop_since = now
            elif now - self._jog_stop_since > JOG_STOP_DELAY:
                if not self._stop_jog():
                    bus.log(f"J{axis} 点动后失能失败", "ERROR")
                self._jog_stop_since = None
        for esc in bus.ids:
            if esc == axis:
                continue
            hkp, hkd = HOLD_GAIN[esc]
            bus.send_mit(esc, bus.hold_targets.get(esc, bus.q.get(esc, 0.0)),
                         0.0, hkp, hkd, 0.0)
        bus.check_fresh(exclude=axis)

    def manual_write(self):
        """Write the released joint's current position as its new zero.

        Leaves the arm holding at the new zero; the host decides when to call
        ``disable()``. (The legacy ``manual_zero_axis`` prompt helper instead
        auto-disables 3 s after the write.)
        """
        self._require_open()
        if self._manual_axis is None:
            raise ZeroingError("not_manual", "call manual_begin() first")
        axis = self._manual_axis
        bus = self.bus
        if self._jog_active:
            self._stop_jog()
        t0 = time.monotonic()
        alive, ack = set_zero_and_save(bus, axis, timeout=8.0)
        if not alive:
            raise ZeroingError("write_unconfirmed",
                               "no reply within 8 s after motor_zero", axis=axis)
        bus.log(f"J{axis} 0xFE/0xAA 已发出（{time.monotonic() - t0:.1f}s，"
                f"{'收到 0xAA 应答' if ack else '0xAA 应答被自复位吞掉，按恢复应答确认'}）",
                "OK")
        bus.hold_targets[axis] = 0.0
        if not bus.enable_axis(axis):
            raise ZeroingError("reenable_failed",
                               "could not re-enable after writing zero", axis=axis)
        bus.hold_except(None, seconds=0.3)
        q_after = bus.q.get(axis)
        ok = q_after is not None and abs(q_after) <= VERIFY_TOL
        code = "ok" if ok else "verify_failed"
        bus.emit("manual_written", phase="manual", axis=axis, q=q_after, code=code)
        self._manual_axis = None
        self._jog_dir = 0
        self._jog_active = False
        return AxisResult(axis, "written" if ok else "verify_failed",
                          q_after=q_after, code=code)

    def manual_cancel(self):
        """Undo a pending manual zero: re-hold the joint at its current angle."""
        if self._manual_axis is None or self.bus is None:
            return
        axis = self._manual_axis
        bus = self.bus
        if self._jog_active:
            self._stop_jog()
        bus.hold_targets[axis] = bus.q.get(axis, 0.0)
        bus.enable_axis(axis)
        bus.emit("manual_cancelled", phase="manual", axis=axis)
        self._manual_axis = None
        self._jog_dir = 0
        self._jog_active = False

    # ── 状态 / 收尾 ──
    def disable(self):
        """Stop sending hold frames and disable the arm."""
        if self.bus is None:
            return
        self._manual_axis = None
        self._jog_dir = 0
        self._jog_active = False
        self.bus.disable_all()
        self.bus.emit("phase", phase="disabled")

    def snapshot(self):
        """Thread-safe-enough read-only view for host UIs."""
        bus = self.bus
        if bus is None:
            return {"connected": False, "q": {}, "err": {}, "t_mos": {},
                    "t_coil": {}, "enabled": False, "controlling": False}
        return {
            "connected": not self.link.closed,
            "q": dict(bus.q),
            "err": dict(bus.err),
            "t_mos": dict(bus.t_mos),
            "t_coil": dict(bus.t_coil),
            "enabled": bus._is_arm_enabled(),
            "controlling": bool(bus.controlling),
        }
