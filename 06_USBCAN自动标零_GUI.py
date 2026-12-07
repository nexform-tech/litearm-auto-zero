#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""06_USBCAN自动标零.py 的图形界面（PyQt5）。

复用同目录 CLI 脚本的全部核心逻辑（SLCAN、ArmBus、seek/drive、单轴失能写零、
J4 末端水平人工段），只把交互换成 GUI：
  · 串口扫描/选择、参数设置
  · 7 轴状态表（运行中 5Hz 刷新）
  · 日志窗口
  · 人工步骤对话框：扶近零点 / 写零托住 / J4 推平 / 结束失能
  · 开始 / 停止

CLI 行为不受影响（UI 钩子默认不启用）。

用法：
    python3 06_USBCAN自动标零_GUI.py
    python3 06_USBCAN自动标零_GUI.py --port /dev/ttyACM1
    QT_QPA_PLATFORM=offscreen python3 06_USBCAN自动标零_GUI.py \
        --selftest --port /dev/pts/N          # 离屏自检（--yes + --seek-only + J4）
"""

import argparse
import importlib.util
import math
import pathlib
import sys
import threading
import time

from PyQt5 import QtCore, QtGui, QtWidgets
from PyQt5.QtCore import pyqtSignal, pyqtSlot

HERE = pathlib.Path(__file__).resolve().parent
CORE = HERE / "06_USBCAN自动标零.py"


def load_core():
    spec = importlib.util.spec_from_file_location("litearm_usbcan_zero_core", CORE)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


mod = load_core()


def _excepthook(etype, value, tb):
    """GUI 内未捕获异常写到真实 stderr（stdout 已被日志窗口接管）。"""
    import traceback
    traceback.print_exception(etype, value, tb, file=sys.__stderr__)


sys.excepthook = _excepthook


# ──────────────────────────────────────────────────────────────────────────
# stdout → 日志窗口
# ──────────────────────────────────────────────────────────────────────────
class StreamBridge(QtCore.QObject):
    text = pyqtSignal(str)

    def write(self, s):
        if s:
            self.text.emit(str(s))

    def flush(self):
        pass

    def isatty(self):
        return False


# ──────────────────────────────────────────────────────────────────────────
# 核心脚本的 UI 钩子（在工作线程里调用）
# ──────────────────────────────────────────────────────────────────────────
class QtUi:
    def __init__(self, win):
        self.win = win

    def input(self, prompt=""):
        # 工作线程不能直接碰 GUI 控件：走 stdout 桥（Qt 信号）
        print(f"[UI] {prompt}", flush=True)
        ev = threading.Event()
        box = {}
        self.win.sig_input.emit(str(prompt), ev, box)
        ev.wait()
        return box.get("text", "")

    def wait_enter_holding(self, bus, exclude, prompt):
        """等待人工推轴：持续保持其余轴，并 10Hz 刷新 exclude 显示实时角度。"""
        print(f"[UI] {prompt}", flush=True)
        flag = threading.Event()
        box = {}
        self.win.sig_wait.emit(str(prompt), flag, box, bus, int(exclude))
        t_next = time.monotonic()
        next_refresh = 0.0
        while not flag.is_set():
            mod.check_stop()
            bus.poll(0)
            bus.check_fresh(exclude=exclude)
            for esc in bus.ids:
                if esc == exclude:
                    continue
                hkp, hkd = mod.HOLD_GAIN[esc]
                bus.send_mit(esc, bus.hold_targets[esc], 0.0, hkp, hkd, 0.0)
            now = time.monotonic()
            if now >= next_refresh:
                # 失能轴只对收到的帧回状态：主动刷新才能读到实时角度
                bus.link.send(0x7FF, mod.refresh_cmd(exclude))
                next_refresh = now + 0.1
            t_next = mod._tick(bus, t_next)
        return not box.get("cancel", False)

    def finish_hold(self, bus, prompt):
        """结束/异常时等待人工确认失能；等待期间持续发保持帧。"""
        print(f"[UI] {prompt}", flush=True)
        flag = threading.Event()
        box = {}
        self.win.sig_finish.emit(str(prompt), flag, box, bus)
        t_next = time.monotonic()
        while not flag.is_set():
            mod.check_stop()
            bus.poll(0)
            for esc in bus.ids:
                if bus.err.get(esc) == 1:
                    hkp, hkd = mod.HOLD_GAIN[esc]
                    bus.send_mit(esc, bus.hold_targets[esc], 0.0,
                                 hkp, hkd, 0.0)
            t_next = mod._tick(bus, t_next)
        return True


# ──────────────────────────────────────────────────────────────────────────
# 工作线程：复用核心脚本的流程
# ──────────────────────────────────────────────────────────────────────────
class Worker(threading.Thread):
    def __init__(self, win, port, axes, opts):
        super().__init__(daemon=True)
        self.win = win
        self.port = port
        self.axes = axes
        self.opts = opts
        self.link = None
        self.bus = None

    def run(self):
        rc = 2
        try:
            rc = self._run()
        except KeyboardInterrupt:
            mod.log("已停止。", "WARN")
            if self.bus is not None and self.bus.controlling:
                try:
                    mod._disable_with_prompt(self.bus, self.opts)
                except Exception:               # noqa: BLE001
                    pass
            rc = 130
        except Exception as exc:                # noqa: BLE001
            mod.log(f"{exc.__class__.__name__}: {exc}", "ERROR")
            if self.bus is not None and self.bus.controlling:
                try:
                    mod._disable_with_prompt(self.bus, self.opts)
                except Exception:               # noqa: BLE001
                    pass
            rc = 2
        finally:
            if self.link is not None:
                try:
                    self.link.close()
                except Exception:               # noqa: BLE001
                    pass
            self.win.sig_done.emit(rc)

    def _run(self):
        o = self.opts
        link = mod.SlcanLink(self.port, o.bitrate, o.serial_baud)
        link.open()
        self.link = link
        mod.log(f"已打开 {self.port}（{o.bitrate}）", "OK")

        ids = [1, 2, 3, 4, 5, 6, 7]
        models = dict(mod.DEFAULT_MODELS)
        bus = mod.ArmBus(link, ids, models, o.hz)
        self.bus = bus

        states = mod.read_states(link, ids, models, o.timeout, retries=4)
        mod.print_states(states, ids, models)
        missing = [i for i in ids if i not in states]
        if missing:
            raise RuntimeError("读不到电机反馈："
                               + ", ".join(f"J{i}" for i in missing))
        if any(states[i]["err"] == 0xD for i in ids):
            mod.log("部分轴 err=0xD（失能空闲锁存），属正常。", "INFO")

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

        bad = mod.safety_check(states, ids)
        if bad and not o.takeover:
            for esc, reason in bad:
                mod.log(f"J{esc}：{reason}", "ERROR")
            raise RuntimeError("安全前置检查未通过，未做任何运动")

        bus.latch_hold()
        if not bus.ensure_enabled():
            raise RuntimeError("整臂使能未确认（7 轴 err 未全为 1）")
        mod.log("整臂已使能并锁定当前位姿持位。", "OK")

        results = {}
        hard_fail = False
        for axis in self.axes:
            rc = mod.run_axis(bus, axis, o)
            results[axis] = rc
            if rc == 2:
                hard_fail = True
                break

        mod._finish_hold(bus, o)

        if hard_fail:
            return 2
        if any(rc == 1 for rc in results.values()):
            return 1
        return 0


# ──────────────────────────────────────────────────────────────────────────
# 回零线程：整臂使能 → 所有轴按设定速度到 q=0 → 持续保持
# ──────────────────────────────────────────────────────────────────────────
class HomeWorker(threading.Thread):
    def __init__(self, win, port, opts):
        super().__init__(daemon=True)
        self.win = win
        self.port = port
        self.opts = opts
        self.link = None
        self.bus = None

    def run(self):
        rc = 2
        try:
            rc = self._run()
        except KeyboardInterrupt:
            mod.log("回零已停止。", "WARN")
            if self.bus is not None and self.bus.controlling:
                try:
                    mod._disable_with_prompt(self.bus, self.opts)
                except Exception:               # noqa: BLE001
                    pass
            rc = 130
        except Exception as exc:                # noqa: BLE001
            mod.log(f"{exc.__class__.__name__}: {exc}", "ERROR")
            if self.bus is not None and self.bus.controlling:
                try:
                    mod._disable_with_prompt(self.bus, self.opts)
                except Exception:               # noqa: BLE001
                    pass
            rc = 2
        finally:
            if self.link is not None:
                try:
                    self.link.close()
                except Exception:               # noqa: BLE001
                    pass
            self.win.sig_done.emit(rc)

    def _run(self):
        o = self.opts
        link = mod.SlcanLink(self.port, o.bitrate, o.serial_baud)
        link.open()
        self.link = link
        mod.log(f"已打开 {self.port}（{o.bitrate}）", "OK")

        ids = [1, 2, 3, 4, 5, 6, 7]
        models = dict(mod.DEFAULT_MODELS)
        bus = mod.ArmBus(link, ids, models, o.hz)
        self.bus = bus

        states = mod.read_states(link, ids, models, o.timeout, retries=4)
        mod.print_states(states, ids, models)
        missing = [i for i in ids if i not in states]
        if missing:
            raise RuntimeError("读不到电机反馈："
                               + ", ".join(f"J{i}" for i in missing))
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

        bad = mod.safety_check(states, ids)
        if bad and not o.takeover:
            for esc, reason in bad:
                mod.log(f"J{esc}：{reason}", "ERROR")
            raise RuntimeError("安全前置检查未通过")
        bus.latch_hold()
        if not bus.ensure_enabled():
            raise RuntimeError("整臂使能未确认（7 轴 err 未全为 1）")
        mod.log(f"整臂已使能，开始回零（速度 {o.v_seek:.2f} rad/s）…", "OK")

        targets = {esc: bus.q[esc] for esc in ids}
        t_prev = time.monotonic()
        t_next = time.monotonic()
        while True:
            mod.check_stop()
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
                break
            t_next = mod._tick(bus, t_next)

        qs = ", ".join(f"J{i}={bus.q.get(i, float('nan')):+.3f}" for i in ids)
        mod.log(f"回零完成：{qs}；整臂保持 q≈0。", "OK")
        if getattr(o, "selftest_home", False):
            return 0

        # 持续保持，直到用户点「停止」/关窗
        while True:
            mod.check_stop()
            bus.poll(0)
            bus.check_fresh()
            for esc in ids:
                kp, kd = mod.HOLD_GAIN[esc]
                bus.send_mit(esc, 0.0, 0.0, kp, kd, 0.0)
            t_next = mod._tick(bus, t_next)


# ──────────────────────────────────────────────────────────────────────────
# 单轴人工调零线程
# ──────────────────────────────────────────────────────────────────────────
class ManualZeroWorker(threading.Thread):
    """整臂使能 → 只失能选中轴 → 人手推到目标位置 → 0xFE+0xAA → 回零保持。"""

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
        except KeyboardInterrupt:
            mod.log("单轴手动调零已停止。", "WARN")
            if self.bus is not None and self.bus.controlling:
                try:
                    mod._disable_with_prompt(self.bus, self.opts)
                except Exception:               # noqa: BLE001
                    pass
            rc = 130
        except Exception as exc:                # noqa: BLE001
            mod.log(f"{exc.__class__.__name__}: {exc}", "ERROR")
            if self.bus is not None and self.bus.controlling:
                try:
                    mod._disable_with_prompt(self.bus, self.opts)
                except Exception:               # noqa: BLE001
                    pass
            rc = 2
        finally:
            if self.link is not None:
                try:
                    self.link.close()
                except Exception:               # noqa: BLE001
                    pass
            self.win.sig_done.emit(rc)

    def _run(self):
        o = self.opts
        link = mod.SlcanLink(self.port, o.bitrate, o.serial_baud)
        link.open()
        self.link = link
        mod.log(f"已打开 {self.port}（{o.bitrate}）", "OK")

        ids = [1, 2, 3, 4, 5, 6, 7]
        models = dict(mod.DEFAULT_MODELS)
        bus = mod.ArmBus(link, ids, models, o.hz)
        self.bus = bus

        states = mod.read_states(link, ids, models, o.timeout, retries=4)
        mod.print_states(states, ids, models)
        missing = [i for i in ids if i not in states]
        if missing:
            raise RuntimeError("读不到电机反馈："
                               + ", ".join(f"J{i}" for i in missing))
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

        bad = mod.safety_check(states, ids)
        if bad and not o.takeover:
            for esc, reason in bad:
                mod.log(f"J{esc}：{reason}", "ERROR")
            raise RuntimeError("安全前置检查未通过")

        # 手动调零不再要求先扶到近零点：直接以当前姿态使能锁位，
        # 随后只失能选中的那一根轴交给人手推动。
        bus.latch_hold()
        if not bus.ensure_enabled():
            raise RuntimeError("整臂使能未确认（7 轴 err 未全为 1）")

        rc = mod.manual_zero_axis(bus, self.axis, o)
        mod._finish_hold(bus, o)
        return rc


# ──────────────────────────────────────────────────────────────────────────
# 主窗口
# ──────────────────────────────────────────────────────────────────────────
class MainWindow(QtWidgets.QMainWindow):
    sig_input = pyqtSignal(str, object, object)
    sig_wait = pyqtSignal(str, object, object, object, int)
    sig_finish = pyqtSignal(str, object, object, object)
    sig_done = pyqtSignal(int)

    def __init__(self, selftest=False):
        super().__init__()
        self.worker = None
        self.selftest = selftest
        self.selftest_rc = None

        self.setWindowTitle("USB-CAN 自动标零（06_USBCAN）")
        self.resize(980, 720)

        self._bridge = StreamBridge()
        self._bridge.text.connect(self.append_log)
        sys.stdout = self._bridge
        sys.stderr = self._bridge

        self.ui = QtUi(self)
        mod.UI = self.ui
        mod.STOP.clear()

        self._build_ui()
        self.sig_input.connect(self._on_input)
        self.sig_wait.connect(self._on_wait)
        self.sig_finish.connect(self._on_finish)
        self.sig_done.connect(self._on_done)

        self._timer = QtCore.QTimer(self)
        self._timer.timeout.connect(self.refresh_states)
        self._timer.start(200)

        self._scan_ports(probe=False)
        mod.log("就绪：按 [A] 自动标零全部 7 轴；"
                "按 [1]-[7] 手动标零指定关节；按 [Q] 退出。", "INFO")
        self.lbl_status.setText("就绪：按 A 自动 / 1-7 手动")

    # ── UI ──
    def _build_ui(self):
        central = QtWidgets.QWidget(self)
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)

        # 串口 / 按钮
        top = QtWidgets.QHBoxLayout()
        top.addWidget(QtWidgets.QLabel("SLCAN 串口："))
        self.cb_port = QtWidgets.QComboBox()
        self.cb_port.setEditable(True)
        self.cb_port.setMinimumWidth(320)
        top.addWidget(self.cb_port, 3)
        self.btn_scan = QtWidgets.QPushButton("刷新")
        self.btn_start = QtWidgets.QPushButton("开始")
        self.btn_home = QtWidgets.QPushButton("回零")
        self.btn_stop = QtWidgets.QPushButton("停止")
        self.btn_stop.setEnabled(False)
        self.btn_start.setStyleSheet("font-weight:bold;")
        top.addWidget(self.btn_scan)
        top.addWidget(self.btn_start)
        top.addWidget(self.btn_home)
        top.addWidget(self.btn_stop)
        root.addLayout(top)

        # 参数
        grid = QtWidgets.QGridLayout()
        grid.addWidget(QtWidgets.QLabel("轴顺序："), 0, 0)
        self.edit_axes = QtWidgets.QLineEdit("7,6,5,4,3,2,1")
        self.edit_axes.setToolTip("从 J7 到 J1；逗号分隔")
        grid.addWidget(self.edit_axes, 0, 1)
        grid.addWidget(QtWidgets.QLabel("控制帧率 Hz："), 0, 2)
        self.spin_hz = QtWidgets.QSpinBox()
        self.spin_hz.setRange(10, 100)
        self.spin_hz.setValue(50)
        grid.addWidget(self.spin_hz, 0, 3)
        grid.addWidget(QtWidgets.QLabel("速度 rad/s（推进/回零）："), 1, 0)
        self.spin_v = QtWidgets.QDoubleSpinBox()
        self.spin_v.setRange(0.02, 3.0)
        self.spin_v.setSingleStep(0.02)
        self.spin_v.setValue(0.3)
        grid.addWidget(self.spin_v, 1, 1)
        self.cb_seek = QtWidgets.QCheckBox("只寻位（不写零点）")
        self.cb_yes = QtWidgets.QCheckBox("自动模式（跳过人工确认）")
        self.cb_takeover = QtWidgets.QCheckBox("接管已使能轴")
        grid.addWidget(self.cb_seek, 1, 2)
        grid.addWidget(self.cb_yes, 1, 4)
        grid.addWidget(self.cb_takeover, 1, 5)
        row_manual = QtWidgets.QHBoxLayout()
        row_manual.addWidget(QtWidgets.QLabel("单轴手动调零："))
        self.manual_btns = []
        for i in range(1, 8):
            b = QtWidgets.QPushButton(f"J{i}")
            b.setToolTip(f"只失能 J{i}，人手推到目标位置后设零并回零保持")
            b.clicked.connect(lambda _=False, a=i: self._start_manual(a, False))
            row_manual.addWidget(b)
            self.manual_btns.append(b)
        grid.addLayout(row_manual, 2, 0, 1, 3)
        grid.addWidget(QtWidgets.QLabel("触限稳定 s："), 2, 3)
        self.spin_settle = QtWidgets.QDoubleSpinBox()
        self.spin_settle.setRange(0.0, 3.0)
        self.spin_settle.setSingleStep(0.1)
        self.spin_settle.setValue(1.0)
        self.spin_settle.setToolTip("撞到限位后等待多久再记录角度（取最后 0.2s 平均）")
        grid.addWidget(self.spin_settle, 2, 4)
        root.addLayout(grid)

        # 状态表
        self.table = QtWidgets.QTableWidget(7, 6)
        self.table.setHorizontalHeaderLabels(
            ["轴", "ESC", "q (rad)", "q (°)", "err", "温度"])
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.horizontalHeader().setStretchLastSection(True)
        for row in range(7):
            for col in range(6):
                item = QtWidgets.QTableWidgetItem("--")
                if col == 0:
                    item.setText(f"J{row + 1}")
                self.table.setItem(row, col, item)
        self.table.setMaximumHeight(220)
        root.addWidget(self.table)

        # 日志
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(8000)
        font = self.log.font()
        font.setFamily("monospace")
        self.log.setFont(font)
        root.addWidget(self.log, 1)

        self.lbl_status = QtWidgets.QLabel("就绪")
        root.addWidget(self.lbl_status)

        self.btn_scan.clicked.connect(lambda: self._scan_ports(probe=True))
        self.btn_start.clicked.connect(self._start)
        self.btn_home.clicked.connect(lambda: self._start_home(False))
        self.btn_stop.clicked.connect(self._stop)

    # ── 串口 ──
    def _scan_ports(self, probe=True):
        cur = self.cb_port.currentText().strip()
        self.cb_port.clear()
        ports = mod.list_ports()
        hits = []
        for dev in ports:
            ver = mod.probe_slcan(dev) if probe else None
            self.cb_port.addItem(f"{dev}  SLCAN:{ver}" if ver else dev, dev)
            if ver:
                hits.append(dev)
        if cur:
            idx = self.cb_port.findData(cur)
            if idx >= 0:
                self.cb_port.setCurrentIndex(idx)
            elif self.cb_port.isEditable():
                self.cb_port.setEditText(cur)
        if hits:
            self.cb_port.setCurrentIndex(
                self.cb_port.findData(hits[0]))
            self.lbl_status.setText(f"检测到 SLCAN：{', '.join(hits)}")
        elif probe:
            self.lbl_status.setText("未检测到 SLCAN 应答（可手动输入串口路径）")

    def _current_port(self):
        # 优先当前文本：下拉项显示 "<dev>  SLCAN:<ver>"，手动输入时
        # currentData() 仍是列表里旧项的 data，会覆盖用户输入。
        text = self.cb_port.currentText().strip()
        if text:
            return text.split()[0]
        data = self.cb_port.currentData()
        return str(data) if data else ""

    # ── 开始 / 停止 ──
    def _parse_axes(self):
        text = self.edit_axes.text().replace("，", ",")
        axs = [int(x) for x in text.split(",") if x.strip()]
        if not axs or any(a not in range(1, 8) for a in axs):
            raise ValueError(f"轴顺序非法：{self.edit_axes.text()!r}")
        return axs

    def _start(self):
        if self.worker is not None and self.worker.is_alive():
            return
        port = self._current_port()
        if not port:
            QtWidgets.QMessageBox.warning(self, "参数错误", "请选择/输入 SLCAN 串口。")
            return
        try:
            axes = self._parse_axes()
        except ValueError as exc:
            QtWidgets.QMessageBox.warning(self, "参数错误", str(exc))
            return

        opts = argparse.Namespace(
            hz=float(self.spin_hz.value()),
            v_seek=float(self.spin_v.value()),
            settle_s=float(self.spin_settle.value()),
            seek_only=self.cb_seek.isChecked(),
            yes=self.cb_yes.isChecked(),
            takeover=self.cb_takeover.isChecked(),
            seek_kp=None,
            tau_seek=None,
            backoff_deg=4.5,
            timeout=0.4,
            serial_baud=115200,
            bitrate="S8",
            models="",
            axis=None,
            axes="",
        )

        mod.STOP.clear()
        self._set_running(True)
        self.lbl_status.setText("运行中 …")
        mod.log("=" * 60)
        mod.log(f"开始：串口 {port}，轴 {axes}，{opts.hz:g}Hz，"
                f"{'只寻位' if opts.seek_only else '写零点'}"
                f"{'，自动模式' if opts.yes else ''}")

        self.worker = Worker(self, port, axes, opts)
        self.worker.start()

    def _set_running(self, running):
        for w in (self.btn_start, self.btn_home, self.btn_scan,
                  self.edit_axes, self.spin_hz, self.spin_v,
                  self.cb_seek, self.cb_yes, self.cb_takeover,
                  self.spin_settle, *self.manual_btns):
            w.setEnabled(not running)
        self.btn_stop.setEnabled(running)

    def _start_home(self, home_selftest=False):
        if self.worker is not None and self.worker.is_alive():
            return
        port = self._current_port()
        if not port:
            QtWidgets.QMessageBox.warning(self, "参数错误",
                                          "请选择/输入 SLCAN 串口。")
            return
        opts = argparse.Namespace(
            hz=float(self.spin_hz.value()),
            v_seek=float(self.spin_v.value()),
            settle_s=float(self.spin_settle.value()),
            yes=self.cb_yes.isChecked(),
            takeover=self.cb_takeover.isChecked(),
            timeout=0.4,
            serial_baud=115200,
            bitrate="S8",
            seek_only=False,
            seek_kp=None,
            tau_seek=None,
            backoff_deg=4.5,
            models="",
            axis=None,
            axes="",
            selftest_home=home_selftest,
        )
        if not opts.yes:
            ans = QtWidgets.QMessageBox.question(
                self, "回零",
                f"机械臂将整臂使能，并以 {opts.v_seek:.2f} rad/s 回到零位"
                f"（各关节 q=0），到位后持续保持。\n\n"
                f"请确认机械臂周围安全、无干涉。继续？")
            if ans != QtWidgets.QMessageBox.Yes:
                return
        mod.STOP.clear()
        self._set_running(True)
        self.lbl_status.setText("回零中 …")
        mod.log("=" * 60)
        mod.log(f"回零：串口 {port}，速度 {opts.v_seek:.2f} rad/s")
        self.worker = HomeWorker(self, port, opts)
        self.worker.start()

    def _start_manual(self, axis, manual_selftest=False, confirm=True):
        if self.worker is not None and self.worker.is_alive():
            return
        port = self._current_port()
        if not port:
            QtWidgets.QMessageBox.warning(self, "参数错误",
                                          "请选择/输入 SLCAN 串口。")
            return
        opts = argparse.Namespace(
            hz=float(self.spin_hz.value()),
            v_seek=float(self.spin_v.value()),
            settle_s=float(self.spin_settle.value()),
            yes=self.cb_yes.isChecked(),
            takeover=self.cb_takeover.isChecked(),
            timeout=0.4,
            serial_baud=115200,
            bitrate="S8",
            seek_only=False,
            seek_kp=None,
            tau_seek=None,
            backoff_deg=4.5,
            models="",
            axis=None,
            axes="",
            manual_zero=axis,
            selftest_manual=manual_selftest,
        )
        if confirm and not opts.yes:
            ans = QtWidgets.QMessageBox.question(
                self, "单轴手动调零",
                f"将整臂使能并【只失能 J{axis}】（其余 6 轴保持）。\n\n"
                f"请先扶住 J{axis}；随后用手把它推到目标位置再设零。继续？")
            if ans != QtWidgets.QMessageBox.Yes:
                return
        mod.STOP.clear()
        self._set_running(True)
        self.lbl_status.setText(f"单轴手动调零 J{axis} …")
        mod.log("=" * 60)
        mod.log(f"单轴手动调零：串口 {port}，J{axis}")
        self.worker = ManualZeroWorker(self, port, axis, opts)
        self.worker.start()

    def _stop(self):
        mod.STOP.set()
        self.btn_stop.setEnabled(False)
        self.lbl_status.setText("正在停止（会在安全点失能）…")
        mod.log("用户请求停止。", "WARN")

    def _on_done(self, rc):
        self.worker = None
        self._set_running(False)
        self.lbl_status.setText(f"流程结束（返回码 {rc}）")
        mod.log(f"流程结束，返回码 {rc}。", "OK" if rc == 0 else "ERROR")
        mod.STOP.clear()
        self.selftest_rc = rc
        if self.selftest:
            try:
                pathlib.Path("/tmp/gui_selftest.log").write_text(
                    self.log.toPlainText(), encoding="utf-8")
            except Exception:               # noqa: BLE001
                pass
            QtCore.QTimer.singleShot(300, lambda: QtWidgets.QApplication
                                     .instance().exit(0 if rc == 0 else 1))

    # ── 状态刷新 ──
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

    # ── 人工步骤对话框（主线程） ──
    @pyqtSlot(str, object, object)
    def _on_input(self, prompt, ev, box):
        if self.selftest:                   # 无头自检：自动应答
            if "DISABLE" in prompt:
                box["text"] = "DISABLE"
            else:
                box["text"] = "YES" if "YES" in prompt else ""
            ev.set()
            return
        dlg = QtWidgets.QDialog(self)
        dlg.setWindowTitle("人工操作")
        dlg.setMinimumWidth(620)
        lay = QtWidgets.QVBoxLayout(dlg)
        label = QtWidgets.QLabel(prompt)
        label.setWordWrap(True)
        lay.addWidget(label)
        row = QtWidgets.QHBoxLayout()
        lay.addLayout(row)

        def finish(text):
            box["text"] = text
            ev.set()
            dlg.accept()

        if "DISABLE" in prompt:
            b1 = QtWidgets.QPushButton("失能整臂")
            b2 = QtWidgets.QPushButton("取消")
            b1.clicked.connect(lambda: finish("DISABLE"))
            b2.clicked.connect(lambda: finish(""))
        elif "YES" in prompt:
            b1 = QtWidgets.QPushButton("确认写入（YES）")
            b2 = QtWidgets.QPushButton("取消")
            b1.clicked.connect(lambda: finish("YES"))
            b2.clicked.connect(lambda: finish(""))
        else:
            b1 = QtWidgets.QPushButton("确定")
            b2 = QtWidgets.QPushButton("取消")
            b1.clicked.connect(lambda: finish(""))
            b2.clicked.connect(lambda: finish(""))
        row.addWidget(b1)
        row.addWidget(b2)
        dlg.exec_()
        if not ev.is_set():
            box["text"] = ""
            ev.set()

    @pyqtSlot(str, object, object, object, int)
    def _on_wait(self, prompt, flag, box, bus, exclude):
        if self.selftest:                   # 无头自检：自动确认
            flag.set()
            return
        dlg = QtWidgets.QDialog(self)
        dlg.setWindowTitle("单轴手动调零")
        dlg.setMinimumWidth(620)
        lay = QtWidgets.QVBoxLayout(dlg)
        label = QtWidgets.QLabel(
            prompt + "\n\n（等待期间其余 6 轴由脚本持续保持使能）\n"
                     "⚠ 写入零点后立即回零，3 秒后自动失能整臂，请确认安全。")
        label.setWordWrap(True)
        lay.addWidget(label)
        lbl_angle = QtWidgets.QLabel()
        lbl_angle.setStyleSheet(
            "font-size: 22px; font-weight: bold; color: #1a6fb5;")
        lay.addWidget(lbl_angle)

        def refresh_angle():
            q = bus.q.get(exclude)
            err = bus.err.get(exclude)
            if q is not None:
                lbl_angle.setText(
                    f"J{exclude} 当前角：{q:+.4f} rad "
                    f"({math.degrees(q):+.1f}°)，err=0x{(err or 0):X}")

        timer = QtCore.QTimer(dlg)
        timer.timeout.connect(refresh_angle)
        timer.start(100)
        refresh_angle()
        row = QtWidgets.QHBoxLayout()
        lay.addLayout(row)
        done = QtWidgets.QPushButton("写入零点（回零后 3s 自动失能）")
        cancel = QtWidgets.QPushButton("取消")
        done.clicked.connect(lambda: (flag.set(), dlg.accept()))
        cancel.clicked.connect(
            lambda: (box.__setitem__("cancel", True), flag.set(), dlg.reject()))
        # 手动标零键盘：同数字或 Enter 写零，Esc 放弃
        QtWidgets.QShortcut(QtGui.QKeySequence(str(exclude)), dlg,
                            activated=done.click)
        QtWidgets.QShortcut(QtGui.QKeySequence("Return"), dlg,
                            activated=done.click)
        QtWidgets.QShortcut(QtGui.QKeySequence("Escape"), dlg,
                            activated=cancel.click)
        row.addWidget(done)
        row.addWidget(cancel)
        dlg.exec_()
        if not flag.is_set():
            box["cancel"] = True
            flag.set()

    @pyqtSlot(str, object, object, object)
    def _on_finish(self, prompt, flag, box, bus):
        if self.selftest:
            flag.set()
            return
        dlg = QtWidgets.QDialog(self)
        dlg.setWindowTitle("结束保持")
        dlg.setMinimumWidth(560)
        lay = QtWidgets.QVBoxLayout(dlg)
        label = QtWidgets.QLabel(
            prompt + "\n\n等待期间脚本会持续发送 MIT 保持帧。\n"
                     "⚠ 失能后重力关节会下垂，请先托住/支撑。")
        label.setWordWrap(True)
        lay.addWidget(label)
        btn = QtWidgets.QPushButton("失能整臂")
        lay.addWidget(btn)

        def done():
            flag.set()
            dlg.accept()

        btn.clicked.connect(done)
        dlg.rejected.connect(done)   # 关窗也视为确认失能
        dlg.exec_()
        if not flag.is_set():
            flag.set()

    # ── 日志 ──
    def append_log(self, text):
        self.log.moveCursor(self.log.textCursor().End)
        self.log.insertPlainText(text)
        self.log.moveCursor(self.log.textCursor().End)

    def keyPressEvent(self, event):
        if event.isAutoRepeat():
            return
        if self.worker is not None and self.worker.is_alive():
            super().keyPressEvent(event)
            return
        text = event.text().lower()
        if text == "a":
            self._start()
        elif len(text) == 1 and text in "1234567":
            self._start_manual(int(text), confirm=False)
        elif text == "q":
            self.close()
        else:
            super().keyPressEvent(event)

    def closeEvent(self, event):
        if self.worker is not None and self.worker.is_alive():
            mod.STOP.set()
            self.worker.join(2.0)
            if self.worker.is_alive():
                self.lbl_status.setText("仍在停止中，请稍后再关窗口")
                event.ignore()
                return
        event.accept()


def main():
    ap = argparse.ArgumentParser(description="06_USBCAN自动标零.py 的 GUI")
    ap.add_argument("--port", default="", help="预填 SLCAN 串口")
    ap.add_argument("--selftest", action="store_true",
                    help="离屏自检：--yes + --seek-only + 轴 4，完成后退出")
    ap.add_argument("--selftest-full", action="store_true",
                    help="离屏自检：完整写零 + J4 手动段（对话框自动应答）")
    ap.add_argument("--selftest-home", action="store_true",
                    help="离屏自检：整臂回零（模拟器可用 SIM_Q0 设初始角）")
    ap.add_argument("--selftest-manual", action="store_true",
                    help="离屏自检：单轴手动调零（J4，对话框自动应答）")
    args = ap.parse_args()

    # 桌面为 200% 缩放：启用 High DPI，避免字太小
    QtWidgets.QApplication.setAttribute(QtCore.Qt.AA_EnableHighDpiScaling, True)
    QtWidgets.QApplication.setAttribute(QtCore.Qt.AA_UseHighDpiPixmaps, True)
    app = QtWidgets.QApplication(sys.argv)
    win = MainWindow(selftest=(args.selftest or args.selftest_full
                               or args.selftest_home or args.selftest_manual))
    if args.port:
        idx = win.cb_port.findData(args.port)
        if idx >= 0:
            win.cb_port.setCurrentIndex(idx)
        else:
            win.cb_port.setEditText(args.port)
    win.show()

    if (args.selftest or args.selftest_full or args.selftest_home
            or args.selftest_manual):
        def _timeout():
            mod.log("selftest 超时。", "ERROR")
            mod.STOP.set()
            QtWidgets.QApplication.instance().exit(3)

        QtCore.QTimer.singleShot(90000, _timeout)
        if args.selftest_home:
            win.cb_yes.setChecked(True)
            win.spin_hz.setValue(100)
            win.spin_v.setValue(0.5)
            QtCore.QTimer.singleShot(300, lambda: win._start_home(True))
        elif args.selftest_manual:
            win.cb_yes.setChecked(True)
            win.spin_hz.setValue(100)
            win.spin_v.setValue(0.5)
            QtCore.QTimer.singleShot(300, lambda: win._start_manual(4, True))
        else:
            if args.selftest:
                win.cb_yes.setChecked(True)
                win.cb_seek.setChecked(True)
            win.spin_hz.setValue(100)
            win.spin_v.setValue(0.5)
            win.spin_settle.setValue(0.2)
            win.edit_axes.setText("4")
            QtCore.QTimer.singleShot(300, win._start)

    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
