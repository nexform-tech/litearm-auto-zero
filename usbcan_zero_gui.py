#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""极简 PyQt5 外壳：复用 usbcan_zero.py 的已验证流程。

无模态弹窗；所有提示在主窗口的大字提示区完成。
按键：
  A        自动标零（轴顺序默认 J7→J1）
  1-7      手动标零指定关节
  同数字/Enter  写零
  Esc      放弃手动
  D        失能整臂（结束/异常等待时也是确认键）
  Q        退出
"""

import argparse
import math
import os
import sys
import threading
import time

from PyQt5 import QtCore, QtGui, QtWidgets
from PyQt5.QtCore import pyqtSignal, pyqtSlot

_SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "src")
if os.path.isdir(_SRC) and _SRC not in sys.path:
    sys.path.insert(0, _SRC)

import litearm_auto_zero as mod  # noqa: E402

VERSION = mod.__version__
STOP = threading.Event()
JOG_LEAD = mod.JOG_LEAD
JOG_DEADMAN = mod.JOG_DEADMAN
JOG_STOP_DELAY = mod.JOG_STOP_DELAY


def _excepthook(etype, value, tb):
    import traceback
    traceback.print_exception(etype, value, tb, file=sys.__stderr__)


sys.excepthook = _excepthook


class StreamBridge(QtCore.QObject):
    text = pyqtSignal(str)

    def write(self, s):
        if s:
            self.text.emit(str(s))

    def flush(self):
        pass

    def isatty(self):
        return False


def _log_dir():
    """日志目录：可执行文件/脚本旁边的 logs/；不可写时退回用户目录。"""
    if getattr(sys, "frozen", False):
        base = os.path.dirname(os.path.abspath(sys.executable))
    else:
        base = os.path.dirname(os.path.abspath(__file__))
    for d in (os.path.join(base, "logs"),
              os.path.join(os.path.expanduser("~"), "litearm-zero-logs")):
        try:
            os.makedirs(d, exist_ok=True)
            return d
        except OSError:
            continue
    return None


class TeeWriter:
    """stdout/stderr 同时写到界面日志区和文件；文件逐行加时间戳。"""

    def __init__(self, fp, stream):
        self.fp = fp
        self.stream = stream
        self._buf = ""
        self._lock = threading.Lock()

    def write(self, s):
        if not s:
            return
        try:
            self.stream.write(s)
        except Exception:                   # noqa: BLE001
            pass
        if self.fp is None:
            return
        with self._lock:
            self._buf += s
            while "\n" in self._buf:
                line, self._buf = self._buf.split("\n", 1)
                self._write_line(line)

    def _write_line(self, line):
        try:
            self.fp.write(f"[{time.strftime('%H:%M:%S')}] {line}\n")
            self.fp.flush()
        except Exception:                   # noqa: BLE001
            pass

    def flush(self):
        try:
            self.stream.flush()
        except Exception:                   # noqa: BLE001
            pass
        if self.fp is not None:
            with self._lock:
                if self._buf:
                    self._write_line(self._buf)
                    self._buf = ""

    def isatty(self):
        return False


class QtUi:
    """把 CLI 的人工等待改成主窗口内的状态，不再弹模态框。"""

    def __init__(self, win):
        self.win = win

    def input(self, prompt=""):
        ev = threading.Event()
        box = {}
        self.win.sig_input.emit(str(prompt), ev, box)
        ev.wait()
        return box.get("text", "")

    def wait_enter_holding(self, bus, exclude, prompt):
        ev = threading.Event()
        box = {}
        self.win.sig_manual.emit(int(exclude), ev, box)
        t_next = time.monotonic()
        jog_active = False
        jog_target = 0.0
        jog_zero_since = None
        last = time.monotonic()
        jog_speed = float(self.win.spin_v.value())

        def hold_others():
            for esc in bus.ids:
                if esc == exclude:
                    continue
                hkp, hkd = mod.HOLD_GAIN[esc]
                bus.send_mit(esc, bus.hold_targets[esc], 0.0, hkp, hkd, 0.0)

        def stop_jog():
            nonlocal jog_active
            bus.disable_axis(exclude)
            deadline = time.monotonic() + 0.2
            while time.monotonic() < deadline:
                bus.poll(0)
                hold_others()
                if bus.err.get(exclude) in (0x0, 0xD):
                    break
                time.sleep(0.005)
            jog_active = False
            return bus.err.get(exclude) in (0x0, 0xD)

        while not ev.is_set():
            bus.check_stop()
            now = time.monotonic()
            dt = min(max(now - last, 0.0), 0.05)
            last = now
            bus.poll(0)

            direction = self.win.jog_dir
            if direction and now - self.win.jog_stamp > JOG_DEADMAN:
                direction = 0
            if direction:
                jog_zero_since = None
                if not jog_active:
                    bus.hold_targets[exclude] = bus.q.get(exclude, 0.0)
                    try:
                        ok = bus.enable_axis(exclude)
                    except Exception as exc:        # noqa: BLE001
                        mod.log(f"J{exclude} 点动使能失败：{exc}", "ERROR")
                        ok = False
                    if not ok:
                        mod.log(f"J{exclude} 点动使能失败", "ERROR")
                        self.win.jog_dir = 0
                        direction = 0
                    else:
                        jog_active = True
                        jog_target = bus.q.get(exclude, 0.0)
                if jog_active and direction:
                    q_now = bus.q.get(exclude, jog_target)
                    jog_target += direction * jog_speed * dt
                    if abs(jog_target - q_now) > JOG_LEAD:
                        jog_target = q_now + direction * JOG_LEAD
                    lo, hi = mod.STOPS[exclude]
                    jog_target = max(lo, min(hi, jog_target))
                    kp, kd = mod.HOLD_GAIN[exclude]
                    bus.send_mit(exclude, jog_target, 0.0, kp, kd, 0.0)
                    if (bus.err.get(exclude) != 0x1
                            or now - bus.t_rx.get(exclude, 0.0)
                            > mod.FEEDBACK_TIMEOUT):
                        mod.log(f"J{exclude} 点动中反馈/故障，停止", "ERROR")
                        stop_jog()
                        self.win.jog_dir = 0
            elif jog_active:
                if jog_zero_since is None:
                    jog_zero_since = now
                elif now - jog_zero_since > JOG_STOP_DELAY:
                    if not stop_jog():
                        mod.log(f"J{exclude} 点动后失能失败", "ERROR")
                    jog_zero_since = None

            hold_others()
            bus.check_fresh(exclude=exclude)
            t_next = mod.tick(bus, t_next)

        if jog_active:
            if not stop_jog():
                mod.log(f"J{exclude} 点动后失能失败，取消写零", "ERROR")
                box["cancel"] = True
        return "cancel" if box.get("cancel", False) else "write"

    def finish_hold(self, bus, prompt):
        ev = threading.Event()
        box = {}
        self.win.sig_finish.emit(str(prompt), ev, box)
        t_next = time.monotonic()
        while not ev.is_set():
            bus.check_stop()
            bus.poll(0)
            for esc in bus.ids:
                if bus.err.get(esc) == 1:
                    hkp, hkd = mod.HOLD_GAIN[esc]
                    bus.send_mit(esc, bus.hold_targets[esc], 0.0,
                                 hkp, hkd, 0.0)
            t_next = mod.tick(bus, t_next)
        return True


class ManualWorker(threading.Thread):
    def __init__(self, win, port, axis, opts):
        super().__init__(daemon=True)
        self.win = win
        self.port = port
        self.axis = axis
        self.opts = opts
        self.link = None
        self.bus = None

    def run(self):
        rc = 2
        try:
            rc = self._run()
        except (KeyboardInterrupt, mod.ZeroingCancelled):
            mod.log("手动标零已停止。", "WARN")
            if self.bus is not None and self.bus.controlling:
                try:
                    mod.disable_with_prompt(self.bus, yes=self.opts.yes)
                except Exception:                # noqa: BLE001
                    pass
            rc = 130
        except Exception as exc:                 # noqa: BLE001
            mod.log(f"{exc.__class__.__name__}: {exc}", "ERROR")
            if self.bus is not None and self.bus.controlling:
                try:
                    mod.disable_with_prompt(self.bus, yes=self.opts.yes)
                except Exception:                # noqa: BLE001
                    pass
            rc = 2
        finally:
            if self.link is not None:
                try:
                    self.link.close()
                except Exception:                # noqa: BLE001
                    pass
            self.win.sig_done.emit(rc)

    def _run(self):
        o = self.opts
        link = mod.FirmwareLink(port=self.port, log=mod.log)
        link.open()
        self.link = link
        mod.log(f"已打开 {self.port}", "OK")
        ids = [1, 2, 3, 4, 5, 6, 7]
        models = dict(mod.DEFAULT_MODELS)
        bus = mod.ArmBus(link, ids, models, o.hz, stop_event=STOP,
                         ui=getattr(self.win, "ui", None), log=mod.log)
        self.bus = bus
        states = mod.read_states(link, ids, models, o.timeout, retries=4)
        mod.print_states(states, ids, models)
        missing = [i for i in ids if i not in states]
        if missing:
            names = ", ".join(f"J{i}" for i in missing)
            if len(missing) == len(ids):
                raise RuntimeError(
                    "全部轴无反馈：检查电机电源/急停/CAN 线/终端电阻")
            raise RuntimeError(
                f"读不到 {names}：检查该轴电源/接线（其余轴正常）")
        bus.q = {i: states[i]["q"] for i in states}
        bus.err = {i: states[i]["err"] for i in states}
        bus.t_rx = {i: time.monotonic() for i in states}

        ok, changed = mod.handle_enabled_axes(bus, o)
        if not ok:
            raise RuntimeError("整臂已使能且未失能，中止")
        if changed:
            states = mod.read_states(link, ids, models, o.timeout, retries=3)
            if len(states) < len(ids):
                raise RuntimeError("失能后状态读取不全")
            bus.q = {i: states[i]["q"] for i in states}
            bus.err = {i: states[i]["err"] for i in states}
            bus.t_rx = {i: time.monotonic() for i in states}

        bad = mod.auto_clear_before_safety(bus, states, ids)
        if bad and not o.takeover:
            for esc, reason in bad:
                mod.log(f"J{esc}：{reason}", "ERROR")
            raise RuntimeError("安全前置检查未通过")
        bus.latch_hold()
        if not bus.ensure_enabled():
            raise RuntimeError("整臂使能未确认（7 轴 err 未全为 1）")

        rc = mod.manual_zero_axis(bus, self.axis, o)
        mod.finish_hold(bus, yes=o.yes)
        return rc


class HomeWorker(threading.Thread):
    def __init__(self, win, port, opts, axes=None, home_move=True,
                 auto_start=False):
        super().__init__(daemon=True)
        self.win = win
        self.port = port
        self.opts = opts
        self.axes = list(axes or [7, 6, 5, 4, 3, 2, 1])
        self.home_move = home_move
        self.auto_start = auto_start
        self.link = None
        self.bus = None

    def run(self):
        rc = 2
        try:
            rc = self._run()
        except (KeyboardInterrupt, mod.ZeroingCancelled):
            mod.log("已停止。", "WARN")
            if self.bus is not None and self.bus.controlling:
                if getattr(self.win, "_user_disabled", False):
                    try:
                        self.bus.disable_all()
                        mod.log("已失能整臂。按 [E] 重新使能。", "WARN")
                    except Exception:            # noqa: BLE001
                        pass
                else:
                    try:
                        mod.disable_with_prompt(self.bus, yes=self.opts.yes)
                    except Exception:            # noqa: BLE001
                        pass
            rc = 130
        except Exception as exc:                 # noqa: BLE001
            mod.log(f"{exc.__class__.__name__}: {exc}", "ERROR")
            if self.bus is not None and self.bus.controlling:
                if getattr(self.win, "_user_disabled", False):
                    try:
                        self.bus.disable_all()
                        mod.log("已失能整臂。按 [E] 重新使能。", "WARN")
                    except Exception:            # noqa: BLE001
                        pass
                else:
                    try:
                        mod.disable_with_prompt(self.bus, yes=self.opts.yes)
                    except Exception:            # noqa: BLE001
                        pass
            rc = 2
        finally:
            if self.link is not None:
                try:
                    self.link.close()
                except Exception:                # noqa: BLE001
                    pass
            self.win.sig_done.emit(rc)

    def _run(self):
        o = self.opts
        link = mod.FirmwareLink(port=self.port, log=mod.log)
        link.open()
        self.link = link
        mod.log(f"已打开 {self.port}", "OK")
        ids = [1, 2, 3, 4, 5, 6, 7]
        models = dict(mod.DEFAULT_MODELS)
        bus = mod.ArmBus(link, ids, models, o.hz, stop_event=STOP,
                         ui=getattr(self.win, "ui", None), log=mod.log)
        self.bus = bus
        states = mod.read_states(link, ids, models, o.timeout, retries=4)
        mod.print_states(states, ids, models)
        missing = [i for i in ids if i not in states]
        if missing:
            names = ", ".join(f"J{i}" for i in missing)
            if len(missing) == len(ids):
                raise RuntimeError(
                    "全部轴无反馈：检查电机电源/急停/CAN 线/终端电阻")
            raise RuntimeError(
                f"读不到 {names}：检查该轴电源/接线（其余轴正常）")
        bus.q = {i: states[i]["q"] for i in states}
        bus.err = {i: states[i]["err"] for i in states}
        bus.t_rx = {i: time.monotonic() for i in states}

        ok, changed = mod.handle_enabled_axes(bus, o)
        if not ok:
            raise RuntimeError("整臂已使能且未失能，中止")
        if changed:
            states = mod.read_states(link, ids, models, o.timeout, retries=3)
            if len(states) < len(ids):
                raise RuntimeError("失能后状态读取不全")
            bus.q = {i: states[i]["q"] for i in states}
            bus.err = {i: states[i]["err"] for i in states}
            bus.t_rx = {i: time.monotonic() for i in states}

        bad = mod.auto_clear_before_safety(bus, states, ids)
        if bad and not o.takeover:
            for esc, reason in bad:
                mod.log(f"J{esc}：{reason}", "ERROR")
            raise RuntimeError("安全前置检查未通过")
        bus.latch_hold()
        if not bus.ensure_enabled():
            raise RuntimeError("整臂使能未确认（7 轴 err 未全为 1）")
        t_next = time.monotonic()
        if self.home_move:
            out = self._check_range(bus, ids)
            if out:
                raise RuntimeError("无法回零：" + self._range_text(out))
            mod.log(f"整臂已使能，开始回零（速度 {o.v_seek:.2f} rad/s）…",
                    "OK")
            t_next = self._move_to_zero(bus, ids, t_next)
            home_targets = {esc: 0.0 for esc in ids}
            mod.log("回零完成，整臂保持 q≈0。", "OK")
        else:
            home_targets = {esc: bus.q.get(esc, 0.0) for esc in ids}
            mod.log("整臂已使能并保持当前位姿。", "OK")
        for esc in ids:
            bus.hold_targets[esc] = home_targets[esc]
        self.win.sig_homed.emit()
        if self.auto_start:
            # IDLE 按 A：整臂使能后直接跑自动标零，跑完留在 HOME 会话，
            # +/− 点动、选轴、写零、回零都还能用，不会弹“等待失能确认”。
            home_targets = self._run_auto(bus, ids, home_targets)
        selected = None
        t_prev = time.monotonic()
        jog_speed = float(o.v_seek)
        while True:
            bus.check_stop()
            if self.win.home_disable:
                self.win.home_disable = False
                bus.disable_all()
                mod.log("已失能整臂。按 [E] 重新使能。", "WARN")
                return 0
            if self.win.home_auto:
                self.win.home_auto = False
                self.win.jog_dir = 0
                home_targets = self._run_auto(bus, ids, home_targets)
                selected = None
                t_prev = time.monotonic()
                continue
            if self.win.home_home:
                self.win.home_home = False
                self.win.jog_dir = 0
                out = self._check_range(bus, ids)
                if out:
                    mod.log("回零取消：" + self._range_text(out), "ERROR")
                    self.win.sig_homed.emit()
                    continue
                mod.log(f"HOME 回零开始（速度 {o.v_seek:g} rad/s）…", "OK")
                t_next = self._move_to_zero(bus, ids, t_next)
                home_targets = {esc: 0.0 for esc in ids}
                for esc in ids:
                    bus.hold_targets[esc] = 0.0
                self.win.sig_homed.emit()
                mod.log("回零完成，整臂保持 q≈0。", "OK")
                selected = None
                t_prev = time.monotonic()
                continue
            write_ax = self.win.home_write
            if write_ax is not None and write_ax in ids:
                self.win.home_write = None
                self.win.jog_dir = 0
                result = self._write_zero_home(bus, int(write_ax),
                                               home_targets, ids)
                self.win.sig_home_zero.emit(int(write_ax), result)
                # 本轴零点已写完，周期结束；+/- 立即回到默认 J1。
                self.win.home_axis = None
                self.win.jog_dir = 0
                selected = None
                t_prev = time.monotonic()
                continue
            if write_ax is not None:
                self.win.home_write = None
            now = time.monotonic()
            dt = min(max(now - t_prev, 0.0), 0.05)
            t_prev = now
            direction = self.win.jog_dir
            if direction and now - self.win.jog_stamp > JOG_DEADMAN:
                direction = 0
            ax = self.win.home_axis
            if ax not in ids:
                ax = 1          # 未选择关节时默认点动 J1，方便转水平仪
            if ax != selected:
                home_targets[ax] = bus.q.get(ax, 0.0)
                selected = ax
                lo, hi = mod.STOPS[ax]
                q0 = home_targets[ax]
                if q0 < lo - 0.2 or q0 > hi + 0.2:
                    mod.log(
                        f"J{ax} q={q0:+.3f} 超出软限 "
                        f"[{lo:+.3f},{hi:+.3f}]；点动不夹限，"
                        f"请朝行程内点动", "WARN")
            if direction and bus.err.get(ax) != 0x1:
                # 失能状态按 +/-：先把目标轴使能，再转动
                for esc in ids:
                    bus.hold_targets[esc] = home_targets[esc]
                bus.hold_targets[ax] = bus.q.get(ax, 0.0)
                mod.log(f"J{ax} 未使能，先使能再点动…", "WARN")
                try:
                    ok = bus.enable_axis(ax)
                except Exception as exc:        # noqa: BLE001
                    mod.log(f"J{ax} 点动前使能失败：{exc}", "ERROR")
                    ok = False
                if not ok:
                    mod.log(f"J{ax} 点动前使能失败", "ERROR")
                    self.win.jog_dir = 0
                    direction = 0
                else:
                    home_targets[ax] = bus.q.get(ax, 0.0)
                if (direction
                        and time.monotonic() - self.win.jog_stamp
                        > JOG_DEADMAN):
                    direction = 0
            if direction:
                q_now = bus.q.get(ax, home_targets[ax])
                home_targets[ax] += direction * jog_speed * dt
                if abs(home_targets[ax] - q_now) > JOG_LEAD:
                    home_targets[ax] = q_now + direction * JOG_LEAD
                lo, hi = mod.STOPS[ax]
                if lo <= q_now <= hi:
                    home_targets[ax] = max(lo, min(hi, home_targets[ax]))
            bus.poll(0)
            bus.check_fresh()
            for esc in ids:
                kp, kd = mod.HOLD_GAIN[esc]
                bus.send_mit(esc, home_targets[esc], 0.0, kp, kd, 0.0)
            t_next = mod.tick(bus, t_next)


    def _check_range(self, bus, ids):
        out = []
        for esc in ids:
            q = bus.q.get(esc)
            if q is None:
                continue
            lo, hi = mod.STOPS[esc]
            if q < lo - 0.2 or q > hi + 0.2:
                out.append((esc, q, lo, hi))
        return out

    def _range_text(self, out, advice=True):
        parts = []
        for e, q, lo, hi in out:
            hint = ""
            if abs(abs(q) - math.pi) < 0.3:
                hint = "（q≈±π：零点很可能写偏了 180°）"
            parts.append(f"J{e} q={q:+.3f} 超出软限 [{lo:+.3f},{hi:+.3f}]{hint}")
        text = "; ".join(parts)
        if advice:
            text += "；先手动把该轴移回行程，或对该轴单独手动标零"
        return text

    def _run_auto(self, bus, ids, home_targets):
        """整臂自动标零；整臂必须已使能持位。返回新的保持目标。"""
        self.win.auto_busy = True
        try:
            out = self._check_range(bus, ids)
            if out:
                # 自动标零不依赖名义软限：逐轴撞硬限位重新定零，
                # 正是零点写偏时的修复手段，所以只提示不拒绝。
                mod.log("自动标零：以下轴超出名义软限，仍继续"
                        "（会按硬限位重新定零）："
                        + self._range_text(out, advice=False), "WARN")
            for esc in ids:
                bus.hold_targets[esc] = home_targets[esc]
            mod.log("自动标零开始…", "OK")
            results = {}
            try:
                for axis in self.axes:
                    rc = mod.run_axis(bus, axis, self.opts)
                    results[axis] = rc
                    if rc == 2:
                        break
            except (KeyboardInterrupt, mod.ZeroingCancelled):
                raise
            except Exception as exc:        # noqa: BLE001
                mod.log(f"自动标零异常：{exc}", "ERROR")
                if bus.controlling:
                    mod.disable_with_prompt(bus, yes=self.opts.yes)
            home_targets = {esc: bus.q.get(esc, 0.0) for esc in ids}
            for esc in ids:
                bus.hold_targets[esc] = home_targets[esc]
            summary = "  ".join(
                f"J{a}={r}" for a, r in sorted(results.items()))
            mod.log(f"自动标零结束：{summary}", "WARN")
            self.win.sig_homed.emit()
            return home_targets
        finally:
            self.win.auto_busy = False

    def _move_to_zero(self, bus, ids, t_next):
        o = self.opts
        targets = {esc: bus.q.get(esc, 0.0) for esc in ids}
        t_prev = time.monotonic()
        while True:
            bus.check_stop()
            now = time.monotonic()
            dt = min(max(now - t_prev, 0.0), 0.05)
            t_prev = now
            done = True
            for esc in ids:
                step = o.v_seek * dt
                d = -targets[esc]
                targets[esc] += max(-step, min(step, d))
                if abs(targets[esc]) > 1e-3:
                    done = False
            bus.poll(0)
            bus.check_fresh()
            for esc in ids:
                kp, kd = mod.HOLD_GAIN[esc]
                bus.send_mit(esc, targets[esc], 0.0, kp, kd, 0.0)
            if done:
                return t_next
            t_next = mod.tick(bus, t_next)

    def _write_zero_home(self, bus, axis, home_targets, ids):
        for esc in ids:
            bus.hold_targets[esc] = home_targets[esc]
        bus.hold_targets[axis] = bus.q.get(axis, 0.0)
        mod.log(f"HOME 写零 J{axis}：只失能该轴…", "WARN")
        bus.disable_axis(axis)
        # 只等 50ms，减少重力关节在写零前下垂
        deadline = time.monotonic() + 0.05
        while time.monotonic() < deadline:
            bus.poll(0)
            bus.hold_except(axis, seconds=0.02, check=False)
            if bus.err.get(axis) in (0x0, 0xD):
                break
        if bus.err.get(axis) == 0x1:
            mod.log(f"HOME 写零 J{axis}：失能失败", "ERROR")
            return "FAIL"
        alive, ack = mod.set_zero_and_save(bus, axis)
        if not alive:
            mod.log(f"HOME 写零 J{axis}：0xFE/0xAA 无应答", "ERROR")
            home_targets[axis] = bus.q.get(axis, 0.0)
            return "FAIL"
        home_targets[axis] = 0.0
        for esc in ids:
            bus.hold_targets[esc] = home_targets[esc]
        if not bus.enable_axis(axis):
            mod.log(f"HOME 写零 J{axis}：重新使能失败", "ERROR")
            return "FAIL"
        bus.hold_except(None, seconds=0.5, check=False)
        q = bus.q.get(axis)
        if q is not None and abs(q) <= mod.VERIFY_TOL:
            mod.log(f"HOME 写零 J{axis} 成功，q={q:+.4f}", "OK")
            return "OK"
        mod.log(f"HOME 写零 J{axis} 后 q 超差：{q}", "WARN")
        return "WARN"


class MainWindow(QtWidgets.QMainWindow):
    sig_input = pyqtSignal(str, object, object)
    sig_manual = pyqtSignal(int, object, object)
    sig_finish = pyqtSignal(str, object, object)
    sig_homed = pyqtSignal()
    sig_home_zero = pyqtSignal(int, str)
    sig_done = pyqtSignal(int)

    def __init__(self, port=""):
        super().__init__()
        self.worker = None
        self.ui_mode = "IDLE"
        self._ev = None
        self._box = None
        self._manual_axis = None
        self.home_axis = None
        self.home_write = None
        self.home_auto = False
        self.home_home = False
        self.home_disable = False
        self.auto_busy = False
        self._user_disabled = False
        self.jog_dir = 0
        self.jog_stamp = 0.0
        self._mouse_jog_dir = 0
        self.setWindowTitle(f"litearm 自动/手动标零 v{VERSION}")
        self.resize(980, 720)
        self.setFocusPolicy(QtCore.Qt.StrongFocus)

        self._bridge = StreamBridge()
        self._bridge.text.connect(self.append_log)
        self._log_fp = None
        self.log_path = ""
        log_dir = _log_dir()
        if log_dir:
            path = os.path.join(
                log_dir, time.strftime("zero-%Y%m%d-%H%M%S.log"))
            try:
                self._log_fp = open(path, "a", encoding="utf-8",
                                    buffering=1)
                self.log_path = path
            except OSError:
                self._log_fp = None
        self._tee = TeeWriter(self._log_fp, self._bridge)
        sys.stdout = self._tee
        sys.stderr = self._tee

        self.ui = QtUi(self)
        STOP.clear()

        self._build_ui()
        print(f"===== {time.strftime('%Y-%m-%d %H:%M:%S')} "
              f"litearm-zero v{VERSION} 启动 =====", flush=True)
        print(f"命令行：{' '.join(sys.argv)}", flush=True)
        print(f"工作目录：{os.getcwd()}", flush=True)
        if self.log_path:
            print(f"日志文件：{self.log_path}", flush=True)
        else:
            print("日志文件：无法创建（只显示在本窗口）", flush=True)
        self.sig_input.connect(self._on_input)
        self.sig_manual.connect(self._on_manual)
        self.sig_finish.connect(self._on_finish)
        self.sig_homed.connect(self._on_homed)
        self.sig_home_zero.connect(self._on_home_zero)
        self.sig_done.connect(self._on_done)

        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self.refresh_states)
        self._timer.start(200)
        self._jog_timer = QtCore.QTimer(self)
        self._jog_timer.timeout.connect(self._mouse_jog_tick)
        self._jog_timer.start(100)

        self._scan_ports()
        if port:
            idx = self.cb_port.findData(port)
            if idx < 0:
                self.cb_port.addItem(port, port)
                idx = self.cb_port.count() - 1
            self.cb_port.setCurrentIndex(idx)
        self.setFocus()
        self.lbl_prompt.setText(
            "就绪：按 [E] 使能清错；按 [A] 自动标零；"
            "按 [1]-[7] 手动标零；按 [H] 回零；按 [Q] 退出。")
        mod.log("就绪：E 使能清错 / A 自动 / 1-7 手动 / H 回零 / Q 退出。",
                "INFO")

    def _build_ui(self):
        central = QtWidgets.QWidget(self)
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)

        top = QtWidgets.QHBoxLayout()
        top.addWidget(QtWidgets.QLabel("SLCAN 串口："))
        self.cb_port = QtWidgets.QComboBox()
        self.cb_port.setEditable(False)
        self.cb_port.setFocusPolicy(QtCore.Qt.NoFocus)
        self.cb_port.setMinimumWidth(300)
        top.addWidget(self.cb_port, 2)
        self.btn_scan = QtWidgets.QPushButton("刷新")
        self.btn_enable = QtWidgets.QPushButton("[E] 使能清错")
        self.btn_auto = QtWidgets.QPushButton("[A] 自动标零")
        self.btn_home = QtWidgets.QPushButton("[H] 回零")
        self.btn_disable = QtWidgets.QPushButton("[D] 失能")
        for b in (self.btn_scan, self.btn_enable, self.btn_auto,
                  self.btn_home, self.btn_disable):
            b.setFocusPolicy(QtCore.Qt.NoFocus)
            top.addWidget(b)
        root.addLayout(top)

        row = QtWidgets.QHBoxLayout()
        row.addWidget(QtWidgets.QLabel("轴顺序："))
        self.edit_axes = QtWidgets.QLineEdit("7,6,5,4,3,2,1")
        self.edit_axes.setFocusPolicy(QtCore.Qt.ClickFocus)
        self.edit_axes.setValidator(
            QtGui.QRegExpValidator(QtCore.QRegExp(r"^[1-7,，\s]*$"),
                                   self.edit_axes))
        self.edit_axes.setToolTip("输入轴顺序后按 Enter 回到主窗口；逗号分隔")
        self.edit_axes.returnPressed.connect(self.setFocus)
        row.addWidget(self.edit_axes, 1)
        row.addWidget(QtWidgets.QLabel("速度："))
        self.spin_v = QtWidgets.QDoubleSpinBox()
        self.spin_v.setRange(0.02, 3.0)
        self.spin_v.setSingleStep(0.02)
        self.spin_v.setDecimals(2)
        self.spin_v.setValue(0.3)
        self.spin_v.setSuffix(" rad/s")
        self.spin_v.setKeyboardTracking(False)
        self.spin_v.lineEdit().returnPressed.connect(self.setFocus)
        self.spin_v.setToolTip("输入后按 Enter 回到主窗口")
        row.addWidget(self.spin_v)
        root.addLayout(row)

        manual_row = QtWidgets.QHBoxLayout()
        manual_row.addWidget(QtWidgets.QLabel("手动标定："))
        self.manual_btns = []
        for i in range(1, 8):
            b = QtWidgets.QPushButton(f"J{i}")
            b.setFocusPolicy(QtCore.Qt.NoFocus)
            b.setToolTip(f"只失能 J{i}，人手推到目标位置后写零")
            b.clicked.connect(lambda _=False, a=i: self._manual_button(a))
            manual_row.addWidget(b)
            self.manual_btns.append(b)
        manual_row.addSpacing(12)
        manual_row.addWidget(QtWidgets.QLabel("点动："))
        self.btn_jog_minus = QtWidgets.QPushButton("[-]")
        self.btn_jog_plus = QtWidgets.QPushButton("[+]")
        for b in (self.btn_jog_minus, self.btn_jog_plus):
            b.setFocusPolicy(QtCore.Qt.NoFocus)
            b.setToolTip("按住点动；松开停止")
            manual_row.addWidget(b)
        manual_row.addSpacing(12)
        manual_row.addWidget(QtWidgets.QLabel("动作："))
        self.btn_write = QtWidgets.QPushButton("[写零]")
        self.btn_cancel = QtWidgets.QPushButton("[取消]")
        for b in (self.btn_write, self.btn_cancel):
            b.setFocusPolicy(QtCore.Qt.NoFocus)
            manual_row.addWidget(b)
        manual_row.addStretch(1)
        root.addLayout(manual_row)

        self.table = QtWidgets.QTableWidget(7, 6)
        self.table.setHorizontalHeaderLabels(
            ["轴", "ESC", "q (rad)", "q (°)", "err", "温度"])
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
        self.table.setFocusPolicy(QtCore.Qt.NoFocus)
        self.table.horizontalHeader().setStretchLastSection(True)
        for row_i in range(7):
            for col in range(6):
                item = QtWidgets.QTableWidgetItem("--")
                if col == 0:
                    item.setText(f"J{row_i + 1}")
                self.table.setItem(row_i, col, item)
        self.table.setVerticalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        row_h = max(28, self.table.fontMetrics().height() + 8)
        self.table.verticalHeader().setDefaultSectionSize(row_h)
        header_h = self.table.horizontalHeader().sizeHint().height()
        self.table.setFixedHeight(7 * row_h + header_h + 6)
        root.addWidget(self.table)

        self.lbl_prompt = QtWidgets.QLabel("")
        self.lbl_prompt.setWordWrap(True)
        self.lbl_prompt.setMinimumHeight(64)
        self.lbl_prompt.setStyleSheet(
            "font-size:16px; font-weight:bold; color:#1a6fb5;")
        root.addWidget(self.lbl_prompt)

        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(3000)
        self.log.setFocusPolicy(QtCore.Qt.NoFocus)
        font = self.log.font()
        font.setFamily("monospace")
        self.log.setFont(font)
        root.addWidget(self.log, 1)

        self.lbl_status = QtWidgets.QLabel("就绪")
        root.addWidget(self.lbl_status)

        self.btn_scan.clicked.connect(self._scan_ports)
        self.btn_enable.clicked.connect(self._start_enable)
        self.btn_auto.clicked.connect(self._auto_button)
        self.btn_home.clicked.connect(self._home_button)
        self.btn_disable.clicked.connect(self._stop)
        self.btn_jog_plus.pressed.connect(
            lambda: self._jog_button_pressed(+1))
        self.btn_jog_plus.released.connect(self._jog_button_released)
        self.btn_jog_minus.pressed.connect(
            lambda: self._jog_button_pressed(-1))
        self.btn_jog_minus.released.connect(self._jog_button_released)
        self.btn_write.clicked.connect(self._mouse_write)
        self.btn_cancel.clicked.connect(self._mouse_cancel)
        self._update_action_buttons()

    # ── 串口 / 参数 ──
    def _scan_ports(self):
        cur = self.cb_port.currentData()
        self.cb_port.clear()
        for dev in mod.list_ports():
            self.cb_port.addItem(dev, dev)
        if cur:
            idx = self.cb_port.findData(cur)
            if idx >= 0:
                self.cb_port.setCurrentIndex(idx)

    def _current_port(self):
        data = self.cb_port.currentData()
        if data:
            return str(data)
        return self.cb_port.currentText().strip()

    def _parse_axes(self):
        text = self.edit_axes.text().replace("，", ",")
        axes = [int(x) for x in text.split(",") if x.strip()]
        if not axes or any(a not in range(1, 8) for a in axes):
            raise ValueError(f"轴顺序非法：{self.edit_axes.text()!r}")
        return axes

    def _opts(self, manual_zero=0):
        return argparse.Namespace(
            hz=50.0,
            v_seek=float(self.spin_v.value()),
            settle_s=1.0,
            seek_only=False,
            yes=False,
            takeover=False,
            seek_kp=None,
            tau_seek=None,
            backoff_deg=5.0,
            timeout=0.4,
            serial_baud=115200,
            bitrate="S8",
            models="",
            axis=None,
            axes="",
            manual_zero=manual_zero,
            selftest_manual=False,
        )

    # ── 启动 ──
    def _start_auto(self):
        if self.worker is not None and self.worker.is_alive():
            return
        port = self._current_port()
        if not port:
            self._show("请选择/输入 SLCAN 串口。")
            return
        try:
            axes = self._parse_axes()
        except ValueError as exc:
            self._show(str(exc))
            return
        opts = self._opts()
        STOP.clear()
        self.home_axis = None
        self.home_write = None
        self.home_auto = False
        self.home_home = False
        self.home_disable = False
        self._user_disabled = False
        self._show("自动标零启动…")
        mod.log("=" * 60)
        mod.log(f"自动：串口 {port}，轴 {axes}，"
                f"{opts.hz:g}Hz，速度 {opts.v_seek:g} rad/s")
        self.worker = HomeWorker(self, port, opts, axes=axes,
                                 home_move=False, auto_start=True)
        self.worker.start()
        self._set_controls_enabled(False)
        self._update_action_buttons()
        self.setFocus()

    def _start_manual(self, axis):
        if self.worker is not None and self.worker.is_alive():
            return
        port = self._current_port()
        if not port:
            self._show("请选择/输入 SLCAN 串口。")
            return
        opts = self._opts(manual_zero=axis)
        STOP.clear()
        self._show(f"J{axis} 手动标零启动…")
        mod.log("=" * 60)
        mod.log(f"手动：串口 {port}，J{axis}")
        self.worker = ManualWorker(self, port, axis, opts)
        self.worker.start()
        self._set_controls_enabled(False)
        self._update_action_buttons()
        self.setFocus()

    def _start_home(self):
        if self.worker is not None and self.worker.is_alive():
            return
        port = self._current_port()
        if not port:
            self._show("请选择/输入 SLCAN 串口。")
            return
        try:
            axes = self._parse_axes()
        except ValueError as exc:
            self._show(str(exc))
            return
        opts = self._opts()
        STOP.clear()
        self.home_axis = None
        self.home_write = None
        self.home_auto = False
        self.home_home = False
        self.home_disable = False
        self._user_disabled = False
        self._show("回零中…")
        mod.log("=" * 60)
        mod.log(f"回零：{port}，速度 {opts.v_seek:g} rad/s")
        self.worker = HomeWorker(self, port, opts, axes=axes,
                                 home_move=True)
        self.worker.start()
        self._set_controls_enabled(False)
        self._update_action_buttons()
        self.setFocus()

    def _start_enable(self):
        if self.worker is not None and self.worker.is_alive():
            return
        port = self._current_port()
        if not port:
            self._show("请选择/输入 SLCAN 串口。")
            return
        try:
            axes = self._parse_axes()
        except ValueError as exc:
            self._show(str(exc))
            return
        opts = self._opts()
        STOP.clear()
        self.home_axis = None
        self.home_write = None
        self.home_auto = False
        self.home_home = False
        self.home_disable = False
        self._user_disabled = False
        self._show("使能清错中…")
        mod.log("=" * 60)
        mod.log(f"使能清错：{port}，速度 {opts.v_seek:g} rad/s")
        self.worker = HomeWorker(self, port, opts, axes=axes,
                                 home_move=False)
        self.worker.start()
        self._set_controls_enabled(False)
        self._update_action_buttons()
        self.setFocus()

    def _auto_button(self):
        if self.auto_busy:
            mod.log("鼠标/按钮 [自动]：自动标零进行中，已忽略", "WARN")
            return
        if (self.ui_mode == "HOME"
                and self.worker is not None and self.worker.is_alive()):
            self.home_auto = True
            self.jog_dir = 0
            mod.log("鼠标/按钮 [自动]：HOME 自动标零", "INFO")
            self._show("自动标零中…")
            return
        self._start_auto()

    def _home_button(self):
        if self.auto_busy:
            mod.log("鼠标/按钮 [回零]：自动标零进行中，已忽略", "WARN")
            return
        if (self.ui_mode == "HOME"
                and self.worker is not None and self.worker.is_alive()):
            self.home_home = True
            self.jog_dir = 0
            mod.log("鼠标/按钮 [回零]：HOME 回零", "INFO")
            self._show("回零中…")
            return
        self._start_home()

    def _stop(self):
        if self.ui_mode == "FINISH" and self._ev is not None:
            self._ev.set()
            self._show("失能中…")
            return
        if self.worker is not None and self.worker.is_alive():
            # D = 立即失能，一次按键完成，不再二次确认。
            self._user_disabled = True
            mod.log("失能整臂…", "WARN")
            self._show("失能中…")
            if self.auto_busy:
                STOP.set()      # 自动标零中：先中断，再一次性失能
            else:
                self.home_disable = True
            return
        self._show("当前未使能。")

    # ── 状态提示 ──
    def _show(self, text, color="#1a6fb5"):
        self.lbl_prompt.setText(text)
        self.lbl_prompt.setStyleSheet(
            f"font-size:16px; font-weight:bold; color:{color};")

    @pyqtSlot(int, object, object)
    def _on_manual(self, axis, ev, box):
        self.ui_mode = "MANUAL"
        self._ev = ev
        self._box = box
        self._manual_axis = axis
        self.jog_dir = 0
        self.jog_stamp = 0.0
        self._mouse_jog_dir = 0
        self._show(f"J{axis} 手动标零：拖动，或按住 [+]/[-] 点动\n"
                   f"按 [{axis}] 或 [Enter] 写零，按 [Esc] 放弃")
        self._update_action_buttons()

    @pyqtSlot(str, object, object)
    def _on_finish(self, prompt, ev, box):
        self.ui_mode = "FINISH"
        self._ev = ev
        self._box = box
        self._show(f"{prompt}\n托住/支撑后按 [D] 失能整臂")
        self._update_action_buttons()

    @pyqtSlot(int, str)
    def _on_home_zero(self, axis, result):
        color = "#1e7e34" if result == "OK" else "#c82333"
        # 该轴零点已写完，一个周期结束：清掉选择，+/- 回到默认 J1。
        self.home_axis = None
        self.jog_dir = 0
        self._show(f"HOME：J{axis} 写零结果 {result}，本轴周期结束。\n"
                   f"未选择关节：+/- 默认点动 J1；[1]-[7] 选轴，"
                   f"[A] 自动，[H] 回零，[D] 失能。", color)
        self.setFocus()

    @pyqtSlot()
    def _on_homed(self):
        self.ui_mode = "HOME"
        self.home_axis = None
        self.home_write = None
        self.home_auto = False
        self.home_home = False
        self.jog_dir = 0
        self.jog_stamp = 0.0
        self._mouse_jog_dir = 0
        for b in (self.btn_auto, self.btn_home, *self.manual_btns):
            b.setEnabled(True)
        self._show("整臂已使能/保持。\n[A] 自动标零，[1]-[7] 手动，"
                   "同数字/[Enter] 写零，[H] 回零，[+]/[-] 点动，[D] 失能。")
        self._update_action_buttons()

    def _manual_button(self, axis):
        if self.ui_mode == "HOME":
            self._select_home_axis(axis)
        else:
            self._start_manual(axis)

    def _select_home_axis(self, axis):
        self.home_axis = axis
        self.jog_dir = 0
        self.jog_stamp = 0.0
        if axis is None:
            self._show("整臂保持。\n未选择关节："
                       "[+]/[-] 默认点动 J1，[Enter] 写零 J1；"
                       "[A] 自动，[H] 回零，[1]-[7] 选轴；[D] 失能。")
        else:
            self._show(f"整臂保持：J{axis}\n"
                       f"同数字/[Enter] 写零；[+]/[-] 点动；"
                       f"[A] 自动，[H] 回零，[Esc] 取消，[D] 失能。")
        self.setFocus()

    def _home_confirm_zero(self, axis, key_name):
        if self.auto_busy:
            mod.log(f"{key_name}：自动标零进行中，写零已忽略", "WARN")
            return
        if self.home_write is not None:
            mod.log(f"HOME 写零 J{self.home_write} 进行中，忽略 "
                    f"{key_name}（J{axis}）", "WARN")
            return
        self.home_write = axis
        self.jog_dir = 0
        mod.log(f"按键 {key_name}：确认写入 J{axis} 零点"
                f"（0xFE+0xAA）", "WARN")
        self._show(f"HOME：J{axis} 写零中…")

    @pyqtSlot(str, object, object)
    def _on_input(self, prompt, ev, box):
        self.ui_mode = "DISABLE"
        self._ev = ev
        self._box = box
        self._show(f"{prompt}\n按 [D] 失能整臂，按 [Q] 取消")
        self._update_action_buttons()

    @pyqtSlot(int)
    def _on_done(self, rc):
        self.worker = None
        self.ui_mode = "IDLE"
        self._ev = None
        self._box = None
        self.home_axis = None
        self.home_write = None
        self.home_auto = False
        self.home_home = False
        self.home_disable = False
        self.auto_busy = False
        self.jog_dir = 0
        if self._user_disabled:
            self._show("已失能。按 [E] 使能清错，[A] 自动标零。",
                       "#1e7e34")
        else:
            color = "#c82333" if rc not in (0, 130) else "#1e7e34"
            self._show(f"流程结束（返回码 {rc}）。"
                       f"按 [E] 使能，[A] 自动，[1]-[7] 手动，[Q] 退出。",
                       color)
        self._user_disabled = False
        STOP.clear()
        self._set_controls_enabled(True)
        self._update_action_buttons()
        self.setFocus()

    def _set_controls_enabled(self, enabled):
        for w in (self.btn_scan, self.btn_enable, self.btn_auto,
                  self.btn_home, self.edit_axes, self.spin_v,
                  *self.manual_btns):
            w.setEnabled(enabled)

    def _update_action_buttons(self):
        active = self.ui_mode in ("MANUAL", "HOME")
        for b in (self.btn_jog_plus, self.btn_jog_minus,
                  self.btn_write, self.btn_cancel):
            b.setEnabled(active)
        if not active:
            self._mouse_jog_dir = 0
            self.jog_dir = 0

    def _jog_button_pressed(self, direction):
        if self.auto_busy:
            mod.log("鼠标点动：自动标零进行中，已忽略", "WARN")
            return
        if self.ui_mode not in ("MANUAL", "HOME"):
            mod.log("鼠标点动：当前状态不支持", "WARN")
            return
        self._mouse_jog_dir = direction
        self.jog_dir = direction
        self.jog_stamp = time.monotonic()
        mod.log(f"鼠标按住 {'+' if direction > 0 else '-'}：开始点动",
                "INFO")

    def _jog_button_released(self):
        if self._mouse_jog_dir == 0:
            return
        self._mouse_jog_dir = 0
        self.jog_dir = 0
        mod.log("鼠标松开：停止点动", "INFO")

    def _mouse_jog_tick(self):
        if self._mouse_jog_dir and self.ui_mode in ("MANUAL", "HOME"):
            self.jog_dir = self._mouse_jog_dir
            self.jog_stamp = time.monotonic()

    def _mouse_write(self):
        if self.ui_mode == "MANUAL" and self._manual_axis is not None:
            mod.log(f"鼠标 [写零]：确认写入 J{self._manual_axis} 零点"
                    f"（0xFE+0xAA）", "WARN")
            self._box["cancel"] = False
            self._ev.set()
            self._set_mode("IDLE", f"J{self._manual_axis} 写零中…")
        elif self.ui_mode == "HOME":
            ax = self.home_axis if self.home_axis is not None else 1
            self._home_confirm_zero(ax, "鼠标写零")
        else:
            mod.log("鼠标 [写零]：当前状态不支持", "WARN")

    def _mouse_cancel(self):
        if self.ui_mode == "MANUAL":
            mod.log(f"鼠标 [取消]：放弃 J{self._manual_axis}，不写零",
                    "WARN")
            self._box["cancel"] = True
            self._ev.set()
            self._set_mode("IDLE", "已放弃，按 [A] 或 [1]-[7] 重新开始。")
        elif self.ui_mode == "HOME":
            mod.log("鼠标 [取消]：取消 HOME 点动选择", "INFO")
            self._select_home_axis(None)
        else:
            mod.log("鼠标 [取消]：当前状态不支持", "WARN")

    def _set_mode(self, mode, text):
        self.ui_mode = mode
        self._show(text)
        self._update_action_buttons()

    # ── 键盘 ──
    def keyPressEvent(self, event):
        key = event.key()
        raw = event.text()
        is_jog = (raw in ("+", "=", "-")
                  or key in (QtCore.Qt.Key_Plus, QtCore.Qt.Key_Minus))
        if event.isAutoRepeat():
            # 长按 +/- 只刷新死手心跳，不重复写日志
            if is_jog and self.ui_mode in ("MANUAL", "HOME"):
                self.jog_dir = 1 if (raw in ("+", "=")
                                     or key == QtCore.Qt.Key_Plus) else -1
                self.jog_stamp = time.monotonic()
            return
        # 任何按键都给出日志反馈，即使是当前状态下的无效键
        mod.log(f"按键 {self._key_name(key, raw)}｜{self._state_hint()}",
                "INFO")
        if is_jog and self.ui_mode in ("MANUAL", "HOME"):
            self.jog_dir = 1 if (raw in ("+", "=")
                                 or key == QtCore.Qt.Key_Plus) else -1
            self.jog_stamp = time.monotonic()
            return
        text = raw.lower()

        if self.ui_mode == "MANUAL":
            if ((len(text) == 1 and text == str(self._manual_axis))
                    or key in (QtCore.Qt.Key_Return, QtCore.Qt.Key_Enter)):
                mod.log(f"按键 {self._key_name(key, raw)}："
                        f"确认写入 J{self._manual_axis} 零点"
                        f"（0xFE+0xAA）", "WARN")
                self._box["cancel"] = False
                self._ev.set()
                self._set_mode("IDLE", f"J{self._manual_axis} 写零中…")
            elif key == QtCore.Qt.Key_Escape:
                mod.log(f"按键 Esc：放弃 J{self._manual_axis} 手动标零，"
                        f"不写零", "WARN")
                self._box["cancel"] = True
                self._ev.set()
                self._set_mode("IDLE", "已放弃，按 [A] 或 [1]-[7] 重新开始。")
            else:
                mod.log(f"按键 {self._key_name(key, raw)}："
                        f"MANUAL J{self._manual_axis} 只接受同数字/"
                        f"[Enter] 写零或 [Esc] 放弃，已忽略", "WARN")
            return

        if self.ui_mode == "FINISH":
            if text == "d":
                self._ev.set()
                self._set_mode("IDLE", "失能中…")
            return

        if self.ui_mode == "DISABLE":
            if text == "d":
                self._box["text"] = "DISABLE"
            elif text == "q":
                self._box["text"] = ""
            else:
                return
            self._ev.set()
            self._set_mode("IDLE", "处理中…")
            return

        if self.ui_mode == "HOME":
            if self.auto_busy and text not in ("d", "q"):
                mod.log(f"按键 {self._key_name(key, raw)}：自动标零进行中，"
                        f"已忽略（[D] 停止）", "WARN")
                return
            if len(text) == 1 and text in "1234567":
                axis = int(text)
                if self.home_axis == axis:
                    self._home_confirm_zero(axis, text)
                else:
                    mod.log(f"按键 {text}：HOME 选中 J{axis}；"
                            f"同数字/[Enter] 写零", "INFO")
                    self._select_home_axis(axis)
            elif key in (QtCore.Qt.Key_Return, QtCore.Qt.Key_Enter):
                ax = self.home_axis if self.home_axis is not None else 1
                self._home_confirm_zero(ax, "Enter")
            elif text == "a":
                self.home_auto = True
                self.jog_dir = 0
                mod.log("按键 A：HOME 自动标零", "INFO")
                self._show("自动标零中…")
            elif text == "h":
                self.home_home = True
                self.jog_dir = 0
                mod.log("按键 H：HOME 回零", "INFO")
                self._show("回零中…")
            elif key == QtCore.Qt.Key_Escape:
                mod.log("按键 Esc：取消 HOME 点动选择", "INFO")
                self._select_home_axis(None)
            elif text == "d":
                mod.log("按键 D：停止并失能", "WARN")
                self._stop()
            elif text == "q":
                self.close()
            else:
                mod.log(f"按键 {self._key_name(key, raw)}：HOME 只接受 "
                        f"[A]/[1]-[7]/[+]/[-]/[Enter]/[H]/[Esc]/[D]/[Q]，"
                        f"已忽略", "WARN")
            return

        if text == "d":
            self._stop()
            return
        if text == "q":
            self.close()
            return
        if self.worker is not None and self.worker.is_alive():
            return
        if text == "e":
            self._start_enable()
        elif text == "a":
            self._start_auto()
        elif len(text) == 1 and text in "1234567":
            self._start_manual(int(text))
        elif text == "h":
            self._start_home()

    def _key_name(self, key, text):
        if text and text.isprintable() and text.strip():
            return text
        mapping = {
            QtCore.Qt.Key_Return: "Enter",
            QtCore.Qt.Key_Enter: "Enter",
            QtCore.Qt.Key_Escape: "Esc",
            QtCore.Qt.Key_Plus: "+",
            QtCore.Qt.Key_Minus: "-",
            QtCore.Qt.Key_Left: "Left",
            QtCore.Qt.Key_Right: "Right",
            QtCore.Qt.Key_Up: "Up",
            QtCore.Qt.Key_Down: "Down",
            QtCore.Qt.Key_Space: "Space",
        }
        return mapping.get(
            key, QtGui.QKeySequence(key).toString() or f"Key_{key}")

    def _state_hint(self):
        busy = self.worker is not None and self.worker.is_alive()
        if self.ui_mode == "MANUAL":
            ax = self._manual_axis
            return (f"MANUAL J{ax}：按 [{ax}] 或 [Enter] 写零，"
                    f"[Esc] 放弃")
        if self.ui_mode == "HOME":
            ax = self.home_axis if self.home_axis is not None else "1(默认)"
            return (f"HOME J{ax}：[A] 自动，[1]-[7] 选轴，"
                    f"同数字/[Enter] 写零，[H] 回零，[+]/[-] 点动，"
                    f"[Esc] 取消，[D] 失能")
        if self.ui_mode == "FINISH":
            return "等待失能确认：按 [D]"
        if self.ui_mode == "DISABLE":
            return "等待确认：[D] 失能 / [Q] 取消"
        if busy:
            return "运行中：A/1-7/H/Q 被忽略，按 [D] 停止"
        return ("IDLE：[E] 使能清错，[A] 自动，[1]-[7] 手动，"
                "[H] 回零，[D] 失能，[Q] 退出")

    def keyReleaseEvent(self, event):
        if event.isAutoRepeat():
            return
        raw = event.text()
        if (raw in ("+", "=", "-")
                or event.key() in (QtCore.Qt.Key_Plus,
                                   QtCore.Qt.Key_Minus)):
            if self.ui_mode in ("MANUAL", "HOME"):
                self.jog_dir = 0
        super().keyReleaseEvent(event)

    # ── 表格刷新 ──
    def refresh_states(self):
        worker = self.worker
        bus = worker.bus if worker is not None else None
        if bus is None:
            return
        for row, esc in enumerate(range(1, 8)):
            q = bus.q.get(esc)
            err = bus.err.get(esc)
            tm = bus.t_mos.get(esc)
            tc = bus.t_coil.get(esc)
            vals = [
                f"J{esc}", f"0x{esc:02X}",
                f"{q:+.4f}" if q is not None else "--",
                f"{q * 57.29578:+.1f}" if q is not None else "--",
                f"0x{err:X}" if err is not None else "--",
                f"{tm}℃/{tc}℃" if tm is not None else "--",
            ]
            for col, text in enumerate(vals):
                item = self.table.item(row, col)
                if item is not None and item.text() != text:
                    item.setText(text)
        if self.ui_mode == "MANUAL" and self._manual_axis is not None:
            q = bus.q.get(self._manual_axis)
            if q is not None:
                self._show(
                    f"J{self._manual_axis} 当前角：q={q:+.4f} rad "
                    f"({math.degrees(q):+.1f}°)\n"
                    f"拖动或按住 [+]/[-] 点动；按 [{self._manual_axis}] "
                    f"或 [Enter] 写零，按 [Esc] 放弃")
        elif self.ui_mode == "HOME":
            ax = self.home_axis if self.home_axis is not None else 1
            q = bus.q.get(ax)
            if q is not None:
                name = (f"J{ax}" if self.home_axis is not None
                        else "J1（默认）")
                self._show(
                    f"整臂保持：{name} 当前角 q={q:+.4f} rad "
                    f"({math.degrees(q):+.1f}°)\n"
                    f"同数字/[Enter] 写零；[+]/[-] 点动；"
                    f"[A] 自动，[H] 回零，[Esc] 取消，[D] 失能。")

    # ── 日志 / 关窗 ──
    def append_log(self, text):
        if not hasattr(self, "log"):
            return
        cursor = self.log.textCursor()
        cursor.movePosition(QtGui.QTextCursor.End)
        for line in text.splitlines(keepends=True):
            fmt = QtGui.QTextCharFormat()
            if "[ERR" in line or "[ERROR" in line:
                fmt.setForeground(QtGui.QColor("#c82333"))
            elif "[WARN" in line:
                fmt.setForeground(QtGui.QColor("#b8860b"))
            elif "[ OK ]" in line:
                fmt.setForeground(QtGui.QColor("#1e7e34"))
            cursor.insertText(line, fmt)
        self.log.setTextCursor(cursor)
        self.log.moveCursor(QtGui.QTextCursor.End)

    def closeEvent(self, event):
        if self.ui_mode == "MANUAL" and self._ev is not None:
            self._box["cancel"] = True
            self._ev.set()
        elif self.ui_mode == "FINISH" and self._ev is not None:
            self._ev.set()
        elif self.ui_mode == "DISABLE" and self._ev is not None:
            self._box["text"] = ""
            self._ev.set()
        if self.worker is not None and self.worker.is_alive():
            STOP.set()
            self.worker.join(2.0)
            if self.worker.is_alive():
                self.lbl_status.setText("仍在停止中，请稍后再关窗口")
                event.ignore()
                return
        if self._log_fp is not None:
            try:
                self._tee.flush()
                self._log_fp.close()
            except Exception:               # noqa: BLE001
                pass
            self._log_fp = None
        event.accept()


def main():
    ap = argparse.ArgumentParser(description="litearm 自动/手动标零（旧引擎）")
    ap.add_argument("--port", default="", help="预填 SLCAN 串口")
    ap.add_argument("--version", action="version",
                    version=f"litearm-zero {VERSION}")
    args = ap.parse_args()

    QtWidgets.QApplication.setAttribute(
        QtCore.Qt.AA_EnableHighDpiScaling, True)
    QtWidgets.QApplication.setAttribute(
        QtCore.Qt.AA_UseHighDpiPixmaps, True)
    app = QtWidgets.QApplication(sys.argv)
    win = MainWindow(port=args.port)
    win.show()
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
