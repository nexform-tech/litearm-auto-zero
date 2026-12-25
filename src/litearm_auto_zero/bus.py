"""MIT control bus, state snapshot and safety checks."""

from __future__ import annotations

import threading
import time
from typing import Callable

from .constants import (
    ERR_TEXT,
    FEEDBACK_TIMEOUT,
    HOLD_GAIN,
    TEMP_CLEAR_LIMIT,
)
from .errors import ZeroingCancelled
from .link import _fmt_exc, _msg_value, _states_from_robot_state
from .types import ZeroingEvent


def tick(bus, t_next):
    """睡到下一个控制拍；返回新的下一拍时刻（追帧不超过 3 拍）。"""
    now = time.monotonic()
    if now < t_next:
        time.sleep(t_next - now)
        return t_next + 1.0 / bus.hz
    return max(now, t_next) + 1.0 / bus.hz


class ArmBus:
    def __init__(self, link, ids, models, hz, *, stop_event=None, ui=None,
                 log: Callable[[str, str], None] | None = None,
                 on_event: Callable[[ZeroingEvent], None] | None = None):
        self.link = link
        self.ids = list(ids)
        self.models = models
        self.hz = float(hz)
        self.stop_event = stop_event if stop_event is not None else threading.Event()
        self.ui = ui
        self.log = log or (lambda _text, _level="INFO": None)
        self.on_event = on_event
        self.last_axis_event: ZeroingEvent | None = None
        self.q = {}          # esc -> 最新反馈位置
        self.err = {}        # esc -> 最新 err 码（含固件故障映射）
        self.t_rx = {}       # esc -> 收到反馈的 monotonic 时刻
        self.t_mos = {}
        self.t_coil = {}
        # 保持目标：进入标定时锁定一次，整个流程不跟随实测漂移。
        self.hold_targets = {}
        self.save_acks = set()
        self.controlling = False

        self._arm = getattr(link, "arm", None)
        self._fw_state = None
        self._last_seq = None
        self._soft_off = set()       # 逻辑“单轴失能”= 该轴零增益零力矩

        self._buf_lock = threading.RLock()
        self._arm_lock = threading.RLock()
        self._buf_q = [0.0] * 7
        self._buf_dq = [0.0] * 7
        self._buf_kp = [0.0] * 7
        self._buf_kd = [0.0] * 7
        self._buf_tau = [0.0] * 7
        self._dirty = threading.Event()
        self._sending = False
        self._send_error = None
        self._stop = threading.Event()
        if hasattr(link, "_buses"):
            link._buses.append(self)
        self._sender = threading.Thread(
            target=self._sender_loop, name="litearm-mit-sender", daemon=True)
        self._sender.start()

    # ── 事件 / 停止 ──
    def check_stop(self):
        if self.stop_event is not None and self.stop_event.is_set():
            raise ZeroingCancelled()

    def emit(self, kind: str, **fields) -> ZeroingEvent:
        event = ZeroingEvent(kind=kind, **fields)
        if kind == "axis_done":
            self.last_axis_event = event
        if self.on_event is not None:
            try:
                self.on_event(event)
            except Exception as exc:            # noqa: BLE001
                self.log(f"事件回调失败：{_fmt_exc(exc)}", "WARN")
        return event

    def adopt_states(self, states):
        """Load a read_states() snapshot into the bus."""
        self.q = {i: states[i]["q"] for i in states}
        self.err = {i: states[i]["err"] for i in states}
        self.t_rx = {i: time.monotonic() for i in states}

    # ── 内部：SDK 对象 / 发送线程 / 状态同步 ──
    def _arm_obj(self):
        arm = getattr(self.link, "arm", None)
        return arm if arm is not None else self._arm

    def _sender_loop(self):
        """按 hz 向固件发 CMD_MOVE_MIT_ALL；短时合并同一控制拍的 7 轴更新。"""
        keepalive = max(0.02, min(0.04, 1.0 / max(self.hz, 10.0)))
        while not self._stop.is_set():
            triggered = self._dirty.wait(timeout=keepalive)
            if self._stop.is_set():
                break
            if not self._sending:
                if triggered:
                    self._dirty.clear()
                time.sleep(0.01)
                continue
            if triggered:
                # 合并 send_hold / hold_others 里连续 7 次 send_mit 为一帧
                time.sleep(0.002)
                self._dirty.clear()
            arm = self._arm_obj()
            if arm is None:
                continue
            with self._buf_lock:
                q = list(self._buf_q)
                dq = list(self._buf_dq)
                kp = list(self._buf_kp)
                kd = list(self._buf_kd)
                tau = list(self._buf_tau)
            with self._arm_lock:
                if not self._sending or self._stop.is_set():
                    continue
                try:
                    arm.send_mit_all(q, dq, kp, kd, tau)
                    if self._send_error is not None:
                        self._send_error = None
                except Exception as exc:
                    if self._stop.is_set() or getattr(self.link, "closed", False):
                        break
                    if self._send_error is None:
                        self._send_error = exc

    def stop(self):
        self._stop.set()
        self._sending = False
        self._dirty.set()
        try:
            self._sender.join(timeout=1.5)
        except Exception:
            pass

    def _sync_state(self, st):
        if st is None:
            return
        self._fw_state = st
        seq = getattr(st, "seq", None)
        new_frame = (seq != self._last_seq)
        self._last_seq = seq
        now = time.monotonic()
        states = _states_from_robot_state(st, self.ids, self._soft_off)
        for esc, s in states.items():
            self.q[esc] = s["q"]
            self.err[esc] = s["err"]
            self.t_mos[esc] = s["t_mos"]
            self.t_coil[esc] = s["t_coil"]
            if new_frame or esc not in self.t_rx:
                self.t_rx[esc] = now

    def _refresh_state(self, timeout=0.0):
        arm = self._arm_obj()
        if arm is None:
            return
        if timeout and timeout > 0:
            time.sleep(float(timeout))
        try:
            st = _msg_value(arm.get_state(refresh=False))
        except Exception:
            st = None
        if st is not None:
            self._sync_state(st)

    # ── 收帧 / 状态 ──
    def poll(self, timeout=0.0):
        self._refresh_state(timeout=timeout)

    def missing(self):
        return [i for i in self.ids if i not in self.q]

    def latch_hold(self):
        """把当前实测位置锁为整臂保持目标（之后不再跟随实测）。"""
        self.hold_targets = {i: self.q[i] for i in self.ids if i in self.q}

    def check_fresh(self, grace=FEEDBACK_TIMEOUT, exclude=None):
        if self._send_error is not None:
            raise RuntimeError(f"固件 MIT 指令下发失败：{_fmt_exc(self._send_error)}")
        now = time.monotonic()
        stale = []
        for esc in self.ids:
            if esc == exclude:
                continue
            t = self.t_rx.get(esc)
            if t is None or now - t > grace:
                stale.append(esc)
        if stale:
            raise RuntimeError(
                f"轴反馈中断（>{grace * 1000:.0f}ms）："
                f"{', '.join(f'J{i}' for i in stale)}")
        if self.controlling:
            bad = [i for i in self.ids
                   if i != exclude and self.err.get(i) not in (0x0, 0x1, 0xD)]
            if bad:
                detail = ", ".join(f"J{i}=0x{self.err[i]:X}"
                                   f"({ERR_TEXT.get(self.err[i], '未知')})"
                                   for i in bad)
                raise RuntimeError(f"控制中出现电机故障：{detail}")

    # ── MIT 指令缓冲 ──
    def send_mit(self, esc, q, dq, kp, kd, tau):
        idx = int(esc) - 1
        if not 0 <= idx < 7:
            return
        with self._buf_lock:
            self._buf_q[idx] = float(q)
            self._buf_dq[idx] = float(dq)
            self._buf_kp[idx] = float(kp)
            self._buf_kd[idx] = float(kd)
            self._buf_tau[idx] = float(tau)
        self._dirty.set()

    def send_hold(self, target_esc=None, q_target=0.0, kp=None, kd=None, tau=0.0):
        with self._buf_lock:
            for esc in self.ids:
                idx = int(esc) - 1
                if not 0 <= idx < 7:
                    continue
                if esc == target_esc:
                    self._buf_q[idx] = float(q_target)
                    self._buf_dq[idx] = 0.0
                    self._buf_kp[idx] = float(kp) if kp is not None else 0.0
                    self._buf_kd[idx] = float(kd) if kd is not None else 0.0
                    self._buf_tau[idx] = float(tau)
                else:
                    hkp, hkd = HOLD_GAIN[esc]
                    self._buf_q[idx] = self.hold_targets.get(esc, self.q.get(esc, 0.0))
                    self._buf_dq[idx] = 0.0
                    self._buf_kp[idx] = hkp
                    self._buf_kd[idx] = hkd
                    self._buf_tau[idx] = 0.0
        self._dirty.set()

    def hold_except(self, exclude, seconds=0.0, deadline=None, check=True):
        if deadline is None:
            deadline = time.monotonic() + max(0.0, seconds)
        t_next = time.monotonic()
        while True:
            self.check_stop()
            self.poll(0)
            if check:
                bad = [i for i in self.ids
                       if i != exclude and self.err.get(i) != 0x1]
                if bad:
                    detail = ", ".join(
                        f"J{i}=0x{self.err.get(i, -1):X}" for i in bad)
                    raise RuntimeError(f"保持中的轴失能/故障：{detail}")
            with self._buf_lock:
                for esc in self.ids:
                    if esc == exclude:
                        continue
                    idx = int(esc) - 1
                    if not 0 <= idx < 7:
                        continue
                    hkp, hkd = HOLD_GAIN[esc]
                    self._buf_q[idx] = self.hold_targets.get(esc, self.q.get(esc, 0.0))
                    self._buf_dq[idx] = 0.0
                    self._buf_kp[idx] = hkp
                    self._buf_kd[idx] = hkd
                    self._buf_tau[idx] = 0.0
            self._dirty.set()
            if time.monotonic() >= deadline:
                return
            t_next = tick(self, t_next)

    # ── 使能 / 失能 ──
    def disable_axis(self, esc, repeat=2):
        """只让目标轴零力矩（其余轴保持）；对外仍表现为该轴 err=0。"""
        esc = int(esc)
        self._soft_off.add(esc)
        idx = esc - 1
        with self._buf_lock:
            if 0 <= idx < 7:
                self._buf_q[idx] = self.q.get(esc, 0.0)
                self._buf_dq[idx] = 0.0
                self._buf_kp[idx] = 0.0
                self._buf_kd[idx] = 0.0
                self._buf_tau[idx] = 0.0
        self.err[esc] = 0x0
        self._dirty.set()

    def disable_all(self, repeat=2):
        self._sending = False
        self.controlling = False
        self._dirty.clear()
        arm = self._arm_obj()
        with self._arm_lock:
            if arm is not None:
                for _ in range(max(1, repeat)):
                    try:
                        arm.disable()
                    except Exception as exc:
                        self.log(f"固件失能命令失败：{_fmt_exc(exc)}", "WARN")
        self._soft_off.clear()
        self._send_error = None

    def _is_arm_enabled(self):
        st = self._fw_state
        return bool(st is not None and getattr(st, "enabled", False))

    def _prime_hold(self):
        with self._buf_lock:
            for esc in self.ids:
                idx = int(esc) - 1
                if not 0 <= idx < 7:
                    continue
                if esc in self._soft_off:
                    self._buf_q[idx] = self.q.get(esc, 0.0)
                    self._buf_dq[idx] = 0.0
                    self._buf_kp[idx] = 0.0
                    self._buf_kd[idx] = 0.0
                    self._buf_tau[idx] = 0.0
                else:
                    hkp, hkd = HOLD_GAIN[esc]
                    self._buf_q[idx] = self.hold_targets.get(esc, self.q.get(esc, 0.0))
                    self._buf_dq[idx] = 0.0
                    self._buf_kp[idx] = hkp
                    self._buf_kd[idx] = hkd
                    self._buf_tau[idx] = 0.0
        self._dirty.set()

    def _ensure_arm_enabled(self, timeout=4.0):
        arm = self._arm_obj()
        if arm is None:
            return False
        try:
            with self._arm_lock:
                try:
                    arm.enable(attempts=12)
                except Exception as exc:
                    # 0x06 = 锁存故障/EMERGENCY，须先 reset 再使能
                    if getattr(exc, "code", None) == 0x06:
                        arm.reset()
                        arm.enable(attempts=12)
                    else:
                        raise
        except Exception as exc:
            self.log(f"整臂使能失败：{_fmt_exc(exc)}", "ERROR")
            return False
        self._send_error = None
        deadline = time.monotonic() + max(1.0, float(timeout))
        while time.monotonic() < deadline:
            self.poll(0)
            if self._is_arm_enabled() and all(
                    self.err.get(i) == 0x1 for i in self.ids):
                return True
            time.sleep(0.01)
        self.poll(0)
        left = [i for i in self.ids if self.err.get(i) != 0x1]
        if left:
            self.log("整臂使能后仍有轴未就绪：" + ", ".join(
                f"J{i}=0x{self.err.get(i, -1):X}" for i in left), "WARN")
        return False

    def ensure_enabled(self, timeout=4.0):
        """固件使能整臂并锁定 hold_targets 持位。已使能健康则直接接管。"""
        self.poll(0.05)
        for esc in self.ids:
            if esc not in self.hold_targets:
                self.hold_targets[esc] = self.q.get(esc, 0.0)
        st = self._fw_state
        if self._is_arm_enabled() and all(
                self.err.get(i) == 0x1 for i in self.ids):
            self._soft_off.clear()
            self.controlling = True
            self._sending = True
            self._prime_hold()
            self._dirty.set()
            # 稳定 0.2s 后复核（与旧流程一致）
            end = time.monotonic() + 0.2
            while time.monotonic() < end:
                self.poll(0)
                time.sleep(0.01)
            if all(self.err.get(i) == 0x1 for i in self.ids):
                return True
        # 未使能 / 不健康：先失能再清故障
        if self._is_arm_enabled():
            with self._arm_lock:
                self._sending = False
                try:
                    arm = self._arm_obj()
                    if arm is not None:
                        arm.disable()
                except Exception:
                    pass
            time.sleep(0.05)
            self.poll(0)
            st = self._fw_state
        need_reset = bool(
            st is not None and str(getattr(st, "mode_name", "")) == "EMERGENCY")
        arm = self._arm_obj()
        try:
            with self._arm_lock:
                if arm is not None:
                    if need_reset:
                        arm.reset()
                    else:
                        arm.clear_faults()
        except Exception as exc:
            self.log(f"清故障命令失败：{_fmt_exc(exc)}", "WARN")
        if not self._ensure_arm_enabled(timeout=timeout):
            try:
                with self._arm_lock:
                    if arm is not None:
                        arm.reset()
            except Exception:
                pass
            if not self._ensure_arm_enabled(timeout=timeout):
                return False
        self.controlling = True
        self._soft_off.clear()
        self._sending = True
        self._prime_hold()
        end = time.monotonic() + 0.2
        while time.monotonic() < end:
            self.poll(0)
            if any(self.err.get(i) != 0x1 for i in self.ids):
                break
            time.sleep(0.01)
        self.poll(0)
        bad = [i for i in self.ids if self.err.get(i) != 0x1]
        if bad:
            self.log("使能后仍有轴未就绪：" + ", ".join(
                f"J{i}=0x{self.err.get(i, -1):X}" for i in bad), "WARN")
            try:
                with self._arm_lock:
                    if arm is not None:
                        arm.clear_faults()
            except Exception:
                pass
            end = time.monotonic() + 2.0
            while time.monotonic() < end:
                self.poll(0)
                if all(self.err.get(i) == 0x1 for i in self.ids):
                    break
                time.sleep(0.01)
            left = [i for i in self.ids if self.err.get(i) != 0x1]
            if left:
                self.log("整臂使能失败：" + ", ".join(
                    f"J{i}=0x{self.err.get(i, -1):X}" for i in left)
                    + "；检查电机电源/急停/接线，必要时断电重启", "ERROR")
                return False
        return True

    def enable_axis(self, esc, timeout=2.5):
        """单轴使能/恢复保持；底层固件只能整臂使能，但上层语义保持不变。"""
        esc = int(esc)
        self.poll(0)
        if esc in self._soft_off and self._is_arm_enabled():
            # 逻辑单轴失能 → 仅恢复该轴保持
            self._soft_off.discard(esc)
            self.controlling = True
            self._sending = True
            self._prime_hold()
            deadline = time.monotonic() + max(0.5, float(timeout))
            while time.monotonic() < deadline:
                self.poll(0)
                if self.err.get(esc) == 0x1:
                    return True
                time.sleep(0.01)
            return False
        self._soft_off.discard(esc)
        if self._is_arm_enabled():
            self.controlling = True
            self._sending = True
            self._prime_hold()
            deadline = time.monotonic() + max(0.5, float(timeout))
            while time.monotonic() < deadline:
                self.poll(0)
                if self.err.get(esc) == 0x1:
                    return True
                time.sleep(0.01)
            return False
        # 整臂处于失能（如固件 0x0C 复位后）：整臂重新使能
        if not self._ensure_arm_enabled(timeout=max(2.5, float(timeout) + 2.0)):
            return False
        self.controlling = True
        self._sending = True
        self._prime_hold()
        deadline = time.monotonic() + max(1.0, float(timeout))
        while time.monotonic() < deadline:
            self.poll(0)
            if self.err.get(esc) == 0x1:
                return True
            time.sleep(0.01)
        return False


# ══════════════════════════════════════════════════════════════════════════
# 状态展示 / 安全检查
# ══════════════════════════════════════════════════════════════════════════
def _ui_input(bus, prompt=""):
    ui = getattr(bus, "ui", None)
    if ui is not None and hasattr(ui, "input"):
        return ui.input(prompt)
    return input(prompt)


def handle_enabled_axes(bus, args=None, *, yes=None, takeover=None):
    """检测 err=1 的轴：提示/弹窗失能整臂。返回 (ok, changed)。

    GUI 下 ui.input 会弹出「失能整臂 / 取消」对话框；CLI 下输入 DISABLE。
    --yes 时自动失能（自动化）；--takeover 时不失能，直接保持帧接管。
    """
    if args is not None:
        if yes is None:
            yes = getattr(args, "yes", False)
        if takeover is None:
            takeover = getattr(args, "takeover", False)
    yes = bool(yes)
    takeover = bool(takeover)
    bus.poll(0.1)
    enabled = [i for i in bus.ids if bus.err.get(i) == 0x1]
    if not enabled:
        return True, False
    if takeover:
        bus.log(f"整臂已使能（{', '.join(f'J{i}' for i in enabled)}），"
                f"--takeover：直接以保持帧接管。", "WARN")
        return True, False

    bus.log(f"检测到已使能轴：{', '.join(f'J{i}' for i in enabled)}（err=1）。"
            f"本工具需要整臂失能后才能开始。", "ERROR")
    if yes:
        bus.log("--yes：自动失能整臂。", "WARN")
        ans = "DISABLE"
    else:
        try:
            ans = _ui_input(
                bus,
                "机械臂已处于使能状态（err=1）。请先确认已支撑/托住机械臂，"
                "点击「失能整臂」后继续（或输入 DISABLE；回车中止）：")
        except EOFError:
            ans = ""
    if str(ans).strip().upper() != "DISABLE":
        bus.log("未失能整臂，流程中止。", "ERROR")
        return False, False

    bus.disable_all()
    time.sleep(0.3)
    bus.poll(0.1)
    still = [i for i in bus.ids if bus.err.get(i) == 0x1]
    if still:
        bus.log(f"失能后仍有使能轴：{', '.join(f'J{i}' for i in still)}，中止。",
                "ERROR")
        return False, False
    bus.log("整臂已失能，继续流程。", "OK")
    return True, True


def _clear_driver_fault(arm):
    st = _msg_value(arm.get_state(refresh=False))
    if st is not None and str(getattr(st, "mode_name", "")) == "EMERGENCY":
        arm.reset()
    else:
        arm.clear_faults()


def clear_faults(bus, ids, retries=3):
    """自动清障：对 0x8~0xE 发 0xFB，最多 retries 轮。

    0xD 是失能空闲锁存，交给 ensure_enabled。
    0xB/0xC 是过温锁存码，但电机报的温度是内部模型估算值：堵转/顶死会
    在几秒内把线圈模型从 25℃ 抬到 48℃，物理上并没热。所以按实测温度判：
    MOS/线圈都低于 TEMP_CLEAR_LIMIT 就清一次；清完又立刻回来（真过温或
    真的堵转）就停手，不会反复硬清。返回仍未清除的轴列表。
    """
    for attempt in range(max(1, retries)):
        bus.poll(0)
        bad = [i for i in ids
               if bus.err.get(i) not in (0x0, 0x1, 0xD)]
        if not bad:
            return []
        need_temp = [i for i in bad if bus.err.get(i) in (0xB, 0xC)]
        if need_temp:
            deadline = time.monotonic() + 0.2
            while time.monotonic() < deadline:
                bus.poll(0)
                time.sleep(0.01)
        for esc in bad:
            err = bus.err.get(esc)
            if err in (0xB, 0xC):
                t_mos = bus.t_mos.get(esc)
                t_coil = bus.t_coil.get(esc)
                if (t_mos is None or t_coil is None
                        or max(t_mos, t_coil) >= TEMP_CLEAR_LIMIT):
                    bus.log(f"J{esc} 过温 0x{err:X}"
                            f"（MOS {t_mos}℃ / 线圈 {t_coil}℃），需冷却后再试",
                            "ERROR")
                    continue
                bus.log(f"J{esc} 报 0x{err:X}({ERR_TEXT[err]})，但实测 "
                        f"MOS {t_mos}℃/线圈 {t_coil}℃ 未达 "
                        f"{TEMP_CLEAR_LIMIT:g}℃；按锁存故障清一次", "WARN")
            arm = getattr(bus.link, "arm", None)
            if arm is not None:
                _clear_driver_fault(arm)
            time.sleep(0.02)
        deadline = time.monotonic() + 0.4
        while time.monotonic() < deadline:
            bus.poll(0)
            time.sleep(0.01)
        bus.log(f"自动清障 {attempt + 1}/{retries}："
                + ", ".join(f"J{i}=0x{bus.err.get(i, -1):X}" for i in bad),
                "WARN")
    bus.poll(0)
    return [i for i in ids if bus.err.get(i) not in (0x0, 0x1, 0xD)]


def auto_clear_before_safety(bus, states, ids):
    """先自动清障，再用更新后的 err 做安全检查。"""
    bad = clear_faults(bus, ids)
    if bad:
        for esc in bad:
            bus.log(f"J{esc}=0x{bus.err.get(esc, -1):X} 自动清障失败；"
                    f"检查电源/急停/接线，必要时断电重启", "ERROR")
        return [(esc, "自动清障失败：检查电源/接线") for esc in bad]
    for esc in ids:
        if esc in states and esc in bus.err:
            states[esc]["err"] = bus.err[esc]
    return safety_check(bus, states, ids)


def safety_check(bus, states, ids):
    """返回阻断项列表；空 = 可以接管。"""
    bad = []
    for esc in ids:
        st = states[esc]
        err = st["err"]
        # err=1（已使能）由 handle_enabled_axes 统一处理（失能/接管），这里不拦
        if err not in (0x0, 0x1, 0xD):
            bad.append((esc, f"电机故障 err=0x{err:X}"
                            f"（{ERR_TEXT.get(err, '未知')}）：请先排查/清故障"))
        if st["t_mos"] >= 80 or st["t_coil"] >= 80:
            bus.log(f"J{esc} 温度偏高（MOS {st['t_mos']}℃ / 线圈 {st['t_coil']}℃）",
                    "WARN")
    return bad
