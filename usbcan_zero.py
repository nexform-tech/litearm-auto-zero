#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""测试上位机 ⑥（USB-CAN 版）：USB 转 CAN 直连电机总线自动贴挡标零。

不经 STM32 固件 / litearm SDK，用 USB 转 CAN 模块（SLCAN ASCII 协议：
CANable / CANable2 / CH340-SLCAN 等；**不是 SocketCAN**）直接接机械臂
电机总线（1 Mbps 经典 CAN），从 J7 到 J1 逐轴完成：

    读全轴状态（0xCC 刷新）→ 整臂使能（0xFC）并**锁定当前位姿**作保持目标
    → 逐轴：50Hz 直发 MIT 帧，只有目标轴限速推进 + kp/lead/积分前馈撞
      两侧硬限位；其余 6 轴全程收保持帧、使能持位不动
    → 计算 q_zero → 目标轴限速开到 q_zero
    → **立即只失能当前轴**（0xFD，只打印托住提醒，不再等人工确认），
      其余 6 轴继续持位
    → 0xFE 设零 + 0xAA 写电机 Flash（达妙私有协议，不经固件）
    → 当前轴按新零点重新使能并持位 → 下一轴
    → 提示托住后失能整臂

  可选 `--manual-zero N`：不跑自动标定，只对指定关节做人工调零——
  直接失能该轴（其余轴保持），人手推到目标位置后按 Enter 写入零点
  （0xFE+0xAA），回零保持 3 秒后自动失能整臂。

与 SDK 版（06_SDK自动标零.py）的区别：
  · 不再需要固件 ≥1.14.2 / 0x23 放宽 / 0x0C motor_zero；软限位根本不存在
    于电机侧，MIT 目标可直接推到机械挡块。
  · 撞挡、保持、设零全部由本脚本经 USB-CAN 直发达妙电机帧完成。
  · 标定过程中**整臂始终使能**：寻限位和写零点都只针对当前电机，其余轴
    按锁定的目标刚性持位，不会因失能而下垂/被拖动。

⚠ 真机纪律（务必读）：

  1. **外部 USB-CAN 与 STM32 固件不能同时控制电机总线**：固件运行时会
     持续发探针帧。若臂处于使能态（err=1），脚本会弹窗并提供「失能整臂」，
     点击后发 0xFD 失能再继续（CLI 输入 DISABLE；--yes 自动失能）；
     确认无其它控制源时可用 --takeover 直接发保持帧接管（不失能）。
  2. 整臂在流程开始时一次性使能并锁定当前位置。流程中**只有正在标的
     那根轴会动**；写零时也只失能该轴，其余 6 轴继续使能持位。回到
     q_zero 后**直接写零，不再人工确认**（只打印托住提醒）。
  3. `0xFE` + `0xAA` **不可逆**（覆盖电机 Flash 里的零点）。0xAA 会把电机
     RAM 里的全部参数一并固化，建议先断电重启机械臂再运行。
  4. 全程不得让固件/其他上位机同时动电机；串口不能被 slcand 占用。
  5. J4 单侧参考：撞**正向**限位后往回退 `--backoff-deg`（默认 5°，即
     原 2° 基础上再往内收 3°）作为 q=0。
  6. 电机坐标 = 关节坐标的前提：固件参数 direction=+1、zero_offset=0
     （见 litearm-stm32/User/litearm/params/defaults.c）。若现场改过方向/
     零偏，STOPS 名义挡块角需相应调整。

型号量程依据固件 1.12.4 SE/P 表（defaults.c：J1/J2 DM6248P 120、
J3/J4 DM4340P 40、J5~J7 DM4310P 12.5 Nm；位置量程 J1/J2 12.566、
其余 12.5 rad）。若电机实际 RID_TMAX 不同，用 `--models` 换型号或
改 MODEL_LIMITS 后再跑。

用法：

    python3 usbcan_zero.py                     # 交互选串口 → J7→J1 全标
    python3 usbcan_zero.py --port /dev/ttyACM0
    python3 usbcan_zero.py --list              # 只列出串口
    python3 usbcan_zero.py --status            # 只读全轴状态后退出
    python3 usbcan_zero.py --axes 5,6          # 指定轴/顺序
    python3 usbcan_zero.py --axis 7            # 单轴
    python3 usbcan_zero.py --seek-only         # 只撞限位、算 q_zero，不写电机
    python3 usbcan_zero.py --yes               # 跳过结束确认；已使能时自动失能
    python3 usbcan_zero.py --manual-zero 4     # 只对 J4 做单轴人工调零
    python3 usbcan_zero.py --takeover          # err=1 时直接发保持帧接管（不失能）
    python3 usbcan_zero.py --hz 100 --serial-baud 921600   # 高吞吐链路
"""

from __future__ import annotations

import argparse
import collections
import glob
import math
import os
import select
import sys
import threading
import time

# ── 达妙协议常量 ────────────────────────────────────────────────────────────
CMD_ENABLE = 0xFC
CMD_DISABLE = 0xFD
CMD_CLEAR_ERR = 0xFB
CMD_SET_ZERO = 0xFE
CMD_SAVE = 0xAA
CMD_REFRESH = 0xCC

MODE_OFFSETS = (0x000, 0x100, 0x200, 0x300)   # MIT / POS_VEL / VEL / POS_FORCE

SERIAL_BAUD = 115200        # SLCAN 模块串口侧波特率（USB CDC 固件通常忽略）
CAN_BITRATE = "S8"          # SLCAN 速率码：S8 = 1 Mbps（机械臂总线）

BITRATE_NAME = {
    "S0": "10k", "S1": "20k", "S2": "50k", "S3": "100k",
    "S4": "125k", "S5": "250k", "S6": "500k", "S7": "800k", "S8": "1M",
}

ERR_TEXT = {
    0x0: "失能", 0x1: "已使能", 0x8: "过压", 0x9: "欠压", 0xA: "过流",
    0xB: "MOS 过温", 0xC: "线圈过温", 0xD: "通讯超时(空闲锁存)", 0xE: "过载",
}

# 0xB/0xC 是锁存码，但反馈里的温度是电机内部模型估算值（绕组热点），
# 物理壳体温度可能只有 30~50℃。低于此值才允许 0xFB 清一次。
TEMP_CLEAR_LIMIT = 70.0

# 7 轴默认型号（与固件 defaults.c / litearm.yaml 一致）
DEFAULT_MODELS = {
    1: "DM6248P", 2: "DM6248P",
    3: "DM4340P", 4: "DM4340P",
    5: "DM4310P", 6: "DM4310P", 7: "DM4310P",
}

# 型号 → MIT 定点量程 (Q_MAX, DQ_MAX, TAU_MAX)。
# 依据 litearm-stm32 defaults.c（1.12.4 SE/P 表）：J1/J2 TMAX 120、
# J3/J4 TMAX 40、J5~J7 TMAX 12.5。若电机 RID_TMAX 不同须改这里。
MODEL_LIMITS = {
    "DM6248P": (12.566, 20.0, 120.0),
    "DM4340P": (12.5, 10.0, 40.0),
    "DM4310P": (12.5, 30.0, 12.5),
    # 兼容非 P 版命名（量程按官方 MIT 表；换机时请先核对 RID_TMAX）
    "DM4340": (12.5, 10.0, 28.0),
    "DM4310": (12.5, 30.0, 10.0),
}

# 名义挡块角（rad，相对 URDF 零位；direction=+1、zero_offset=0 时与电机
# 反馈 q 同坐标系）。来自固件仓 1.14.2 设计文档。
STOPS = {
    1: (-2.827433, +2.827433),
    2: (-1.745329, +1.745329),
    3: (-2.827433, +2.827433),
    4: (-3.089233, +0.034907),   # J4 正侧仅 ~2°，单侧参考：撞正向、退 backoff
    5: (-2.827433, +2.827433),
    6: (-1.570796, +1.570796),
    7: (-1.570796, +1.570796),
}
SIDES = {
    1: (-1, +1), 2: (-1, +1), 3: (-1, +1), 4: (+1,),
    5: (-1, +1), 6: (-1, +1), 7: (-1, +1),
}

# 每轴默认推进参数 (seek_kp, tau_seek)：大/重力关节用更大的位置刚度。
# 与 SDK 版 06_SDK自动标零.py 完全一致。
PER_AXIS_GAIN = {
    1: (100.0, 1.0), 2: (150.0, 1.5), 3: (100.0, 1.0), 4: (100.0, 1.0),
    5: (60.0, 0.5), 6: (60.0, 0.5), 7: (60.0, 0.5),
}

# 其余轴刚性保持的 kp/kd（固件 defaults.c 的 mit_kp/mit_kd）。
HOLD_GAIN = {
    1: (400.0, 5.0), 2: (400.0, 5.0), 3: (300.0, 4.0), 4: (300.0, 5.0),
    5: (50.0, 2.5), 6: (50.0, 2.5), 7: (50.0, 2.5),
}

SEEK_LEAD = 0.12         # 目标最多领先实测（rad）：出力封顶 ≈ seek_kp × SEEK_LEAD
MOVE_EPS = 0.002         # 朝 dir 有进展的位移阈值（rad）
STALL_TIME = 0.5         # 满力后连续这么久无进展 → 认定触限（秒）
KI = 60.0                # 积分前馈增益（仿固件，爬静摩擦）
I_MAX = 4.0              # 积分限幅（Nm）
SEEK_TIMEOUT = 60.0      # 单侧巡视时间上限（秒）
VERIFY_TOL = 0.02        # 设零后 q 的验收阈值（rad）
FEEDBACK_TIMEOUT = 0.30  # 控制中某轴超过这么久无反馈 → 判掉线

KP_MAX = 500.0           # 达妙 MIT 帧 kp 定点量程
KD_MAX = 5.0             # 达妙 MIT 帧 kd 定点量程


# ---------------------------------------------------------------- 输出
# 与产线上位机测试项脚本同一套：banner → step → 步骤汇总 → 测试结果。

_LEVELS = {"INFO": "[INFO]", "OK": "[ OK ]", "WARN": "[WARN]", "ERROR": "[ERR ]"}
_ALIAS = {"info": "INFO", "ok": "OK", "warn": "WARN", "warning": "WARN",
          "error": "ERROR", "err": "ERROR", "fatal": "ERROR"}
_COLOR = {"INFO": "\033[36m", "OK": "\033[32m", "WARN": "\033[33m", "ERROR": "\033[31m"}
_RESET = "\033[0m"

# ── GUI 适配钩子（CLI 下全部保持默认行为）──────────────────────────────────
# GUI 可把 UI 设为一个提供 input(prompt) 和 wait_enter_holding(bus, exclude,
# prompt) 的对象；STOP 由 GUI 的「停止」按钮置位，各控制循环会抛
# KeyboardInterrupt 走统一的失能流程。
UI = None
STOP = threading.Event()


def ui_input(prompt=""):
    if UI is not None and hasattr(UI, "input"):
        return UI.input(prompt)
    return input(prompt)


def check_stop():
    if STOP.is_set():
        raise KeyboardInterrupt



def _color_on():
    return sys.stdout.isatty() and not os.environ.get("NO_COLOR")


def log(text, level="INFO"):
    key = str(level or "INFO").strip()
    level = key.upper() if key.upper() in _LEVELS else _ALIAS.get(key.lower(), "INFO")
    tag = _LEVELS[level]
    if _color_on():
        text = f"{_COLOR[level]}{text}{_RESET}"
        tag = f"{_COLOR[level]}{tag}{_RESET}"
    print(f"{tag} {text}", flush=True)


def banner(item, conditions=None):
    print("=" * 78, flush=True)
    print(f"测试项目：{item}", flush=True)
    if conditions:
        if isinstance(conditions, dict):
            for k, v in conditions.items():
                print(f"测试条件：{k}={v}", flush=True)
        else:
            for line in (conditions if isinstance(conditions, (list, tuple))
                         else [conditions]):
                print(f"测试条件：{line}", flush=True)
    print("-" * 78, flush=True)


STEPS = []


def step(name, ok, detail=""):
    ok = bool(ok)
    line = (f"{len(STEPS) + 1}. {name}："
            f"{'通过' if ok else '未通过'}")
    if detail:
        line += f" — {detail}"
    STEPS.append((str(name), ok, str(detail)))
    log(line, "OK" if ok else "ERROR")
    return ok


def _steps_summary():
    if not STEPS:
        return
    print("-" * 78, flush=True)
    print("步骤汇总：", flush=True)
    for i, (name, ok, detail) in enumerate(STEPS, 1):
        print(f"  {i:>2}. [{'OK' if ok else 'FAIL'}] {name}"
              + (f" — {detail}" if detail else ""), flush=True)
    n_ok = sum(1 for _n, ok, _d in STEPS if ok)
    print(f"  合计：{len(STEPS)} 步，通过 {n_ok}，未通过 {len(STEPS) - n_ok}",
          flush=True)


def result(ok, detail="", extra=None):
    _steps_summary()
    print("-" * 78, flush=True)
    log(f"测试结果：{'通过' if ok else '未通过'}", "OK" if ok else "ERROR")
    if detail:
        print(f"明细：{detail}", flush=True)
    if extra:
        if isinstance(extra, dict):
            for k, v in extra.items():
                print(f"  {k}: {v}", flush=True)
        else:
            for line in extra:
                print(f"  {line}", flush=True)
    print("=" * 78, flush=True)
    return 0 if ok else 1


def error(detail):
    _steps_summary()
    log(str(detail), "ERROR")
    return 2


# ══════════════════════════════════════════════════════════════════════════
# 串口后端：POSIX（termios）/ Windows（ctypes Win32），都只用标准库
# ══════════════════════════════════════════════════════════════════════════
class _PosixSerial:
    def __init__(self, device, baud=SERIAL_BAUD):
        import termios
        self._termios = termios
        self.fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            self._saved = termios.tcgetattr(self.fd)
            attrs = termios.tcgetattr(self.fd)
            attrs[0] &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK
                          | termios.ISTRIP | termios.INLCR | termios.IGNCR
                          | termios.ICRNL | termios.IXON | termios.IXOFF
                          | termios.INPCK)
            attrs[1] &= ~termios.OPOST
            attrs[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)
            attrs[2] |= termios.CS8 | termios.CREAD | termios.CLOCAL
            attrs[3] &= ~(termios.ECHO | termios.ECHONL | termios.ICANON
                          | termios.ISIG | termios.IEXTEN)
            speed = getattr(termios, "B%d" % baud)
            attrs[4] = speed
            attrs[5] = speed
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        except Exception:
            os.close(self.fd)
            raise

    def read(self, timeout):
        try:
            r, _w, _x = select.select([self.fd], [], [], max(0.0, timeout))
        except (OSError, ValueError):
            return b""
        if not r:
            return b""
        try:
            return os.read(self.fd, 4096)
        except (BlockingIOError, OSError):
            return b""

    def write(self, data):
        view = memoryview(bytes(data))
        while view:
            try:
                n = os.write(self.fd, view)
            except BlockingIOError:
                time.sleep(0.002)
                continue
            view = view[n:]

    def close(self):
        try:
            self._termios.tcsetattr(self.fd, self._termios.TCSANOW, self._saved)
        except Exception:
            pass
        try:
            os.close(self.fd)
        except OSError:
            pass


class _WinSerial:
    """极简 Win32 串口：CreateFileW + SetCommTimeouts + ReadFile/WriteFile。

    不设置 DCB——USB CDC / CH340 的 SLCAN 模块不依赖串口波特率，
    默认 8N1 即可。读超时配置成「有数据立即返回」的非阻塞语义。
    """

    GENERIC_READ = 0x80000000
    GENERIC_WRITE = 0x40000000
    OPEN_EXISTING = 3

    def __init__(self, device, baud=SERIAL_BAUD):
        import ctypes
        from ctypes import wintypes
        self._ctypes = ctypes
        self._wintypes = wintypes

        class COMMTIMEOUTS(ctypes.Structure):
            _fields_ = [
                ("ReadIntervalTimeout", wintypes.DWORD),
                ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
                ("ReadTotalTimeoutConstant", wintypes.DWORD),
                ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
                ("WriteTotalTimeoutConstant", wintypes.DWORD),
            ]

        self._k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        self._k32.CreateFileW.restype = wintypes.HANDLE
        self._k32.CreateFileW.argtypes = [
            wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, wintypes.LPVOID,
            wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE,
        ]
        self._k32.ReadFile.argtypes = [
            wintypes.HANDLE, wintypes.LPVOID, wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD), wintypes.LPVOID,
        ]
        self._k32.WriteFile.argtypes = [
            wintypes.HANDLE, wintypes.LPCVOID, wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD), wintypes.LPVOID,
        ]
        path = device if device.startswith("\\\\") else "\\\\.\\" + device
        handle = self._k32.CreateFileW(
            path, self.GENERIC_READ | self.GENERIC_WRITE,
            0, None, self.OPEN_EXISTING, 0, None)
        invalid = ctypes.c_void_p(-1).value
        if not handle or handle == invalid:
            raise OSError(ctypes.get_last_error(),
                          "无法打开串口 %s（被占用或无权限）" % device)
        self._h = handle
        self._buf = ctypes.create_string_buffer(4096)
        to = COMMTIMEOUTS(0xFFFFFFFF, 0, 0, 0, 2000)
        self._k32.SetCommTimeouts(self._h, ctypes.byref(to))

    def read(self, timeout):
        deadline = time.monotonic() + max(0.0, timeout)
        while True:
            n = self._wintypes.DWORD(0)
            ok = self._k32.ReadFile(self._h, self._buf, 4096,
                                    self._ctypes.byref(n), None)
            if not ok:
                raise OSError(self._ctypes.get_last_error(), "ReadFile 失败")
            if n.value:
                return self._buf.raw[:n.value]
            if time.monotonic() >= deadline:
                return b""
            time.sleep(0.005)

    def write(self, data):
        data = bytes(data)
        buf = self._ctypes.create_string_buffer(data)
        n = self._wintypes.DWORD(0)
        ok = self._k32.WriteFile(self._h, buf, len(data),
                                 self._ctypes.byref(n), None)
        if not ok or n.value != len(data):
            raise OSError(self._ctypes.get_last_error(), "WriteFile 失败")

    def close(self):
        try:
            self._k32.CloseHandle(self._h)
        except Exception:
            pass


def _open_serial(device, baud=SERIAL_BAUD):
    if os.name == "nt":
        return _WinSerial(device, baud)
    return _PosixSerial(device, baud)


# ══════════════════════════════════════════════════════════════════════════
# SLCAN ASCII 协议
# ══════════════════════════════════════════════════════════════════════════
class SlcanLink:
    """SLCAN 链路：命令走 ASCII，收发标准帧（11 位 ID）。

    SLCAN 命令：C=关闭通道 O=打开通道 S8=1Mbps V=版本
    发送帧：t<3 位 hex id><1 位 hex len><data hex>\\r
    接收帧：同上；z=发送成功应答；\\x07(\\a)=命令/帧被拒。
    """

    def __init__(self, device, bitrate=CAN_BITRATE, serial_baud=SERIAL_BAUD):
        self.device = device
        self.bitrate = bitrate
        self.serial_baud = serial_baud
        self._port = _open_serial(device, serial_baud)
        self._buf = b""
        self.frames = collections.deque()   # (can_id, data)
        self.version = ""
        self.acks = 0
        self.naks = 0

    def pump(self, timeout=0.0):
        chunk = self._port.read(timeout)
        if not chunk:
            return
        self._buf += chunk.replace(b"\n", b"\r")
        while b"\r" in self._buf:
            line, _, self._buf = self._buf.partition(b"\r")
            line = line.strip()
            if line:
                self._line(line)

    def _line(self, line):
        tag = line[:1]
        if tag in (b"t", b"T"):
            try:
                if tag == b"t":
                    can_id = int(line[1:4], 16)
                    n = int(line[4:5], 16)
                    start = 5
                else:
                    can_id = int(line[1:9], 16)
                    n = int(line[9:10], 16)
                    start = 10
                raw = line[start:start + 2 * n]
                if len(raw) == 2 * n:
                    self.frames.append((can_id, bytes.fromhex(raw.decode("ascii"))))
            except ValueError:
                return
        elif tag in (b"z", b"Z"):
            self.acks += 1
        elif tag in (b"\x07", b"\x1a"):
            self.naks += 1
        elif tag in (b"V", b"N", b"v"):
            self.version = line.decode("ascii", "replace")

    def send(self, can_id, data):
        if not 0 <= can_id <= 0x7FF:
            raise ValueError("标准帧 CAN ID 超范围：0x%X" % can_id)
        frame = "t%03X%X%s\r" % (can_id, len(data), bytes(data).hex().upper())
        self._port.write(frame.encode("ascii"))

    def query_version(self):
        self._port.write(b"V\r")
        deadline = time.monotonic() + 0.35
        while time.monotonic() < deadline:
            self.pump(max(0.0, min(0.05, deadline - time.monotonic())))
            if self.version:
                break
        return self.version

    def open(self):
        self._port.write(b"\r")
        time.sleep(0.05)
        self.pump(0.05)
        self._port.write(b"C\r")          # 先关通道（未打开时可能回 BEL，忽略）
        time.sleep(0.05)
        self.pump(0.05)
        self._port.write(self.bitrate.encode("ascii") + b"\r")
        time.sleep(0.05)
        self.pump(0.05)
        self._port.write(b"O\r")          # 打开通道
        time.sleep(0.08)
        self.pump(0.08)
        self.acks = 0                     # 只统计打开通道之后的应答/拒绝
        self.naks = 0
        self.version = self.query_version()
        return self

    def close(self):
        try:
            self._port.write(b"C\r")
            time.sleep(0.02)
        except Exception:
            pass
        self._port.close()

    def drain(self, seconds=0.05):
        self.frames.clear()
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.pump(0.01)
        # drain 期间泵进来的在途帧也要丢掉，否则会被调用方当成
        # 刷新后的新状态（曾导致下一轴把上一轴的 err=1 误判为当前状态）。
        self.frames.clear()


# ══════════════════════════════════════════════════════════════════════════
# 解码 / 组帧（达妙私有协议，与固件 dm_motor_drv.c 逐字段一致）
# ══════════════════════════════════════════════════════════════════════════
def uint_to_float(value, value_min, value_max, bits):
    span = value_max - value_min
    return float(value) * span / float((1 << bits) - 1) + value_min


def float_to_uint(value, value_min, value_max, bits):
    value = float(value)
    if value != value:          # NaN → 中立值（与固件 float_to_uint 一致）
        value = 0.0
    value = max(value_min, min(value_max, value))
    span = value_max - value_min
    return int((value - value_min) * ((1 << bits) - 1) / span)


def parse_feedback(can_id, data):
    """解析状态帧；不是状态帧返回 None。

    达妙状态帧的 CAN ID = MST_ID（默认 0x10+ESC_ID），data[0] 高 4 位 err、
    低 4 位电机 ID。这里不硬编码 MST 范围：只要不是 0x7FF 广播应答的 8 字节
    帧，就按电机状态帧解析（兼容被改过 MST_ID 的电机）。
    """
    if len(data) < 8 or can_id >= 0x7FF:
        return None
    esc = data[0] & 0x0F
    if esc == 0:
        return None
    q_u = (data[1] << 8) | data[2]
    dq_u = (data[3] << 4) | (data[4] >> 4)
    tau_u = ((data[4] & 0x0F) << 8) | data[5]
    return {
        "esc": esc,
        "mst": can_id,
        "err": data[0] >> 4,
        "q_u": q_u,
        "dq_u": dq_u,
        "tau_u": tau_u,
        "t_mos": data[6],
        "t_coil": data[7],
    }


def control_cmd(link, can_id, cmd):
    """达妙 8 字节控制命令：{FF×7, cmd}。cmd: 0xFC 使能 / 0xFD 失能 /
    0xFB 清故障 / 0xFE 设零。CAN ID = 电机 ID + 控制模式偏移。"""
    link.send(can_id, b"\xff" * 7 + bytes([cmd]))


def refresh_cmd(esc):
    return bytes([esc & 0xFF, 0x00, CMD_REFRESH, 0, 0, 0, 0, 0])


def save_cmd(esc):
    return bytes([esc & 0xFF, 0x00, CMD_SAVE, 0x01, 0, 0, 0, 0])


def set_zero_frame():
    return b"\xff" * 7 + bytes([CMD_SET_ZERO])


def mit_data(esc, model, q, dq, kp, kd, tau):
    """MIT 控制帧 8 字节（12/12/12 bit 定点），与 dm_motor_drv.c mit_ctrl
    及 damiao_socketcan.control_mit 一致。"""
    qmax, dqmax, tmax = MODEL_LIMITS[model]
    q_u = float_to_uint(q, -qmax, qmax, 16)
    dq_u = float_to_uint(dq, -dqmax, dqmax, 12)
    kp_u = float_to_uint(kp, 0.0, KP_MAX, 12)
    kd_u = float_to_uint(kd, 0.0, KD_MAX, 12)
    tau_u = float_to_uint(tau, -tmax, tmax, 12)
    return bytes([
        (q_u >> 8) & 0xFF,
        q_u & 0xFF,
        (dq_u >> 4) & 0xFF,
        ((dq_u & 0x0F) << 4) | ((kp_u >> 8) & 0x0F),
        kp_u & 0xFF,
        (kd_u >> 4) & 0xFF,
        ((kd_u & 0x0F) << 4) | ((tau_u >> 8) & 0x0F),
        tau_u & 0xFF,
    ])


def read_states(link, ids, models, timeout=0.4, retries=3):
    """读全部轴状态：0x7FF 0xCC 刷新 → 收 MST 状态帧。返回 {esc: state}。

    注意：drain 要足够长（0.2s）。上一轴失能/停止发帧后，总线上可能还有
    大量在途旧状态帧；drain 太短会让旧帧冒充本次刷新结果（模拟测试中
    出现过下一轴把上一轴的 err=1 当成当前状态而误判）。
    """
    got = {}
    for _attempt in range(max(1, retries)):
        missing = [i for i in ids if i not in got]
        if not missing:
            break
        link.drain(0.2)
        for esc in missing:
            link.send(0x7FF, refresh_cmd(esc))
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            link.pump(min(0.02, max(0.0, deadline - time.monotonic())))
            while link.frames:
                can_id, data = link.frames.popleft()
                fb = parse_feedback(can_id, data)
                if fb and fb["esc"] in ids and fb["esc"] not in got:
                    qmax, dqmax, tmax = MODEL_LIMITS[models[fb["esc"]]]
                    fb["q"] = uint_to_float(fb["q_u"], -qmax, qmax, 16)
                    fb["dq"] = uint_to_float(fb["dq_u"], -dqmax, dqmax, 12)
                    fb["tau"] = uint_to_float(fb["tau_u"], -tmax, tmax, 12)
                    got[fb["esc"]] = fb
            if len(got) >= len(ids):
                break
    return got




# ══════════════════════════════════════════════════════════════════════════
# 总线封装：SLCAN + 状态缓存 + MIT 帧下发
# ══════════════════════════════════════════════════════════════════════════
class ArmBus:
    def __init__(self, link, ids, models, hz):
        self.link = link
        self.ids = list(ids)
        self.models = models
        self.hz = float(hz)
        self.q = {}          # esc -> 最新反馈位置
        self.err = {}        # esc -> 最新 err 码
        self.t_rx = {}       # esc -> 收到反馈的 monotonic 时刻
        self.t_mos = {}
        self.t_coil = {}
        # 保持目标：进入标定时锁定一次，整个流程不跟随实测漂移。
        # 用户要求其余轴「持位、不能动」——锁定目标比每拍跟实测更硬。
        self.hold_targets = {}
        self.save_acks = set()   # 收到过 0xAA 保存应答的 esc
        self.controlling = False

    # ── 收帧 ──
    def poll(self, timeout=0.0):
        self.link.pump(timeout)
        while self.link.frames:
            can_id, data = self.link.frames.popleft()
            if can_id == 0x7FF:
                # 0xAA 保存应答：{id_l, id_h, 0xAA, 0x01, ...}
                if len(data) >= 4 and data[2] == CMD_SAVE:
                    self.save_acks.add(data[0] & 0x0F)
                continue
            fb = parse_feedback(can_id, data)
            if fb is None or fb["esc"] not in self.ids:
                continue
            esc = fb["esc"]
            qmax, dqmax, _tmax = MODEL_LIMITS[self.models[esc]]
            self.q[esc] = uint_to_float(fb["q_u"], -qmax, qmax, 16)
            self.err[esc] = fb["err"]
            self.t_mos[esc] = fb["t_mos"]
            self.t_coil[esc] = fb["t_coil"]
            self.t_rx[esc] = time.monotonic()

    def missing(self):
        return [i for i in self.ids if i not in self.q]

    def latch_hold(self):
        """把当前实测位置锁为整臂保持目标（之后不再跟随实测）。"""
        self.hold_targets = {i: self.q[i] for i in self.ids if i in self.q}

    def check_fresh(self, grace=FEEDBACK_TIMEOUT, exclude=None):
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

    # ── MIT 帧下发 ──
    def send_mit(self, esc, q, dq, kp, kd, tau):
        data = mit_data(esc, self.models[esc], q, dq, kp, kd, tau)
        self.link.send(esc, data)

    def send_hold(self, target_esc=None, q_target=0.0, kp=None, kd=None, tau=0.0):
        """对所有轴发 MIT 帧：其余轴按**锁定的保持目标**刚性持位；
        target_esc 轴用给定目标/增益/前馈。"""
        for esc in self.ids:
            if esc == target_esc:
                self.send_mit(esc, q_target, 0.0, kp, kd, tau)
            else:
                hkp, hkd = HOLD_GAIN[esc]
                self.send_mit(esc, self.hold_targets[esc], 0.0, hkp, hkd, 0.0)

    def hold_except(self, exclude, seconds=0.0, deadline=None, check=True):
        """只给除 exclude 外的轴发保持帧（用于单轴失能/自复位的窗口）。

        exclude 轴此时可能正在失能、自复位或重新使能，不能给它发 MIT。
        其余轴按锁定目标持续持位；check=True 时要求它们保持 err=1。
        """
        if deadline is None:
            deadline = time.monotonic() + max(0.0, seconds)
        t_next = time.monotonic()
        while True:
            check_stop()
            self.poll(0)
            if check:
                bad = [i for i in self.ids
                       if i != exclude and self.err.get(i) != 0x1]
                if bad:
                    detail = ", ".join(
                        f"J{i}=0x{self.err.get(i, -1):X}" for i in bad)
                    raise RuntimeError(f"保持中的轴失能/故障：{detail}")
            for esc in self.ids:
                if esc == exclude:
                    continue
                hkp, hkd = HOLD_GAIN[esc]
                self.send_mit(esc, self.hold_targets[esc], 0.0, hkp, hkd, 0.0)
            if time.monotonic() >= deadline:
                return
            t_next = _tick(self, t_next)

    # ── 使能 / 失能 ──
    def disable_axis(self, esc, repeat=2):
        """只失能一根轴；其余轴由调用方的保持循环继续持位。"""
        for _ in range(max(1, repeat)):
            control_cmd(self.link, esc, CMD_DISABLE)
            time.sleep(0.01)

    def disable_all(self, repeat=2):
        for _ in range(max(1, repeat)):
            for esc in self.ids:
                control_cmd(self.link, esc, CMD_DISABLE)
                time.sleep(0.002)
            time.sleep(0.005)
        self.controlling = False

    def ensure_enabled(self, timeout=4.0):
        """把未使能的轴清障并 0xFC 使能，整臂锁定 hold_targets 持位。

        已使能（err=1）的轴不重新使能、不失能——直接发保持帧接管。
        """
        self.poll(0.05)
        for esc in self.ids:
            err = self.err.get(esc)
            if err == 0x1:
                continue
            if err not in (0x0, 0x1):
                control_cmd(self.link, esc, CMD_CLEAR_ERR)
                time.sleep(0.01)
            control_cmd(self.link, esc, CMD_ENABLE)
            time.sleep(0.01)
        deadline = time.monotonic() + timeout
        t_next = time.monotonic()
        while time.monotonic() < deadline:
            check_stop()
            self.poll(0)
            for esc in self.ids:
                if esc in self.hold_targets:
                    hkp, hkd = HOLD_GAIN[esc]
                    self.send_mit(esc, self.hold_targets[esc], 0.0, hkp, hkd, 0.0)
            if all(self.err.get(i) == 0x1 for i in self.ids):
                self.controlling = True
                # 刚使能时可能有轴还停在 0xD 的瞬态/旧帧上：
                # 先稳定保持 0.2s，再对仍未使能的轴补一次清障+使能。
                self.hold_except(None, seconds=0.2, check=False)
                self.poll(0.05)
                bad = [i for i in self.ids if self.err.get(i) != 0x1]
                if bad:
                    for esc in bad:
                        if self.err.get(esc) == 0xD:
                            control_cmd(self.link, esc, CMD_CLEAR_ERR)
                            time.sleep(0.02)
                        control_cmd(self.link, esc, CMD_ENABLE)
                        time.sleep(0.02)
                    log("使能后仍有轴未就绪：" + ", ".join(
                        f"J{i}=0x{self.err.get(i, -1):X}" for i in bad),
                        "WARN")
                    deadline = time.monotonic() + 2.0
                    t_next = time.monotonic()
                    while time.monotonic() < deadline:
                        self.poll(0)
                        for esc in self.ids:
                            if esc in self.hold_targets:
                                hkp, hkd = HOLD_GAIN[esc]
                                self.send_mit(esc, self.hold_targets[esc],
                                              0.0, hkp, hkd, 0.0)
                        if all(self.err.get(i) == 0x1 for i in self.ids):
                            break
                        t_next = _tick(self, t_next)
                left = [i for i in self.ids if self.err.get(i) != 0x1]
                if left:
                    log("整臂使能失败：" + ", ".join(
                        f"J{i}=0x{self.err.get(i, -1):X}" for i in left)
                        + "；检查电机电源/急停/接线，必要时断电重启",
                        "ERROR")
                    return False
                return True
            t_next = _tick(self, t_next)
        return False

    def enable_axis(self, esc, timeout=2.5):
        """单轴使能：失能/故障时先 0xFB，0xFC 后等 err=1；期间保持其余轴。"""
        self.poll(0)
        if self.err.get(esc) == 0x1:
            self.send_mit(esc, self.hold_targets[esc], 0.0, *HOLD_GAIN[esc], 0.0)
            return True
        err = self.err.get(esc)
        if err not in (0x0, 0x1):
            control_cmd(self.link, esc, CMD_CLEAR_ERR)
            time.sleep(0.01)
        control_cmd(self.link, esc, CMD_ENABLE)
        deadline = time.monotonic() + timeout
        t_next = time.monotonic()
        while time.monotonic() < deadline:
            check_stop()
            self.poll(0)
            for other in self.ids:
                if other == esc:
                    continue
                hkp, hkd = HOLD_GAIN[other]
                self.send_mit(other, self.hold_targets[other], 0.0, hkp, hkd, 0.0)
            if self.err.get(esc) == 0x1:
                # 使能瞬间立刻用锁定目标锁位
                self.send_mit(esc, self.hold_targets[esc], 0.0,
                              *HOLD_GAIN[esc], 0.0)
                return True
            t_next = _tick(self, t_next)
        return False


# ══════════════════════════════════════════════════════════════════════════
# 串口枚举 / 选择
# ══════════════════════════════════════════════════════════════════════════
def list_ports():
    if os.name == "nt":
        ports = []
        try:
            import winreg
            key = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE,
                                 r"HARDWARE\DEVICEMAP\SERIALCOMM")
            i = 0
            while True:
                try:
                    _name, value, _type = winreg.EnumValue(key, i)
                except OSError:
                    break
                ports.append(value)
                i += 1
        except OSError:
            pass
        return sorted(ports)
    patterns = ["/dev/ttyACM*", "/dev/ttyUSB*", "/dev/cu.usb*", "/dev/tty.usb*"]
    ports = set()
    for pattern in patterns:
        ports.update(glob.glob(pattern))
    return sorted(ports)


def probe_slcan(device, serial_baud=SERIAL_BAUD):
    """探测串口是否为 SLCAN 设备：发 V，等版本号（如 V1010）。"""
    port = None
    try:
        port = _open_serial(device, serial_baud)
        time.sleep(0.03)
        port.read(0.05)
        port.write(b"V\r")
        buf = b""
        deadline = time.monotonic() + 0.4
        while time.monotonic() < deadline:
            chunk = port.read(0.05)
            if chunk:
                buf += chunk
                if b"\r" in buf or b"\n" in buf:
                    break
        text = buf.replace(b"\r", b" ").replace(b"\n", b" ").decode(
            "ascii", "replace").strip()
        upper = text.upper()
        if text.upper().startswith("V") or "CANABLE" in upper or "SLCAN" in upper:
            return text
        return None
    except OSError:
        return None
    finally:
        if port is not None:
            try:
                port.close()
            except Exception:
                pass


def choose_port(args):
    """--port 直接用；否则枚举 + 探测 + 交互选择。返回设备路径或 None。"""
    if args.port:
        return args.port

    ports = list_ports()
    if not ports:
        log("没有找到串口设备（/dev/ttyACM*、/dev/ttyUSB* 等）。"
            "请检查 USB-CAN 模块是否插好。", "ERROR")
        return None

    print("扫描串口（发 V 命令探测 SLCAN）：", flush=True)
    hits = []
    for dev in ports:
        ver = probe_slcan(dev, args.serial_baud)
        if ver:
            hits.append(dev)
            print(f"  [SLCAN] {dev}  版本/标识: {ver}", flush=True)
        else:
            print(f"  [  ?  ] {dev}  无 SLCAN 版本应答", flush=True)

    if not hits:
        log("没有检测到 SLCAN 版本应答。若模块是 candleLight/gs_usb 固件（不是 "
            "SLCAN），本脚本无法直接驱动；CH340/CANable(SLCAN) 才可用。"
            "部分 SLCAN 固件不回应 V 命令，可手动指定 --port。", "WARN")
        if args.yes or not sys.stdin.isatty():
            return None
        try:
            ans = ui_input("可直接输入串口路径（如 /dev/ttyACM0，回车退出）：").strip()
        except EOFError:
            return None
        return ans or None
    if len(hits) == 1:
        log(f"使用唯一检测到的 SLCAN 设备：{hits[0]}", "OK")
        return hits[0]

    print("检测到多个 SLCAN 设备，请选择：", flush=True)
    for i, dev in enumerate(hits, 1):
        print(f"  [{i}] {dev}", flush=True)
    if args.yes or not sys.stdin.isatty():
        log(f"非交互模式，默认使用第一个：{hits[0]}", "WARN")
        return hits[0]
    ans = ui_input("输入编号（默认 1）：").strip() or "1"
    try:
        return hits[int(ans) - 1]
    except (ValueError, IndexError):
        log(f"非法选择：{ans}", "ERROR")
        return None


# ══════════════════════════════════════════════════════════════════════════
# 状态展示 / 安全检查
# ══════════════════════════════════════════════════════════════════════════
def print_states(states, ids, models):
    print("-" * 78, flush=True)
    print(f"{'轴':<4}{'ESC':<6}{'MST':<6}{'型号':<10}"
          f"{'q(rad)':>10}{'err':>6}{'T_MOS':>7}{'T_Coil':>7}", flush=True)
    for esc in ids:
        st = states.get(esc)
        if st is None:
            print(f"J{esc:<3} 0x{esc:02X}  0x{esc + 0x10:02X}  "
                  f"{models.get(esc, '?'):<9}{'--':>10}{'--':>6}{'--':>7}{'--':>7}",
                  flush=True)
            continue
        err = st["err"]
        print(f"J{esc:<3} 0x{esc:02X}  0x{st['mst']:02X}  "
              f"{models.get(esc, '?'):<9}{st['q']:+9.4f}  0x{err:<4X}"
              f"{st['t_mos']:>5}℃{st['t_coil']:>5}℃", flush=True)
    print("-" * 78, flush=True)
    for esc in ids:
        st = states.get(esc)
        if st is None or esc not in STOPS:
            continue
        lo, hi = STOPS[esc]
        q = st["q"]
        if q < lo - 0.2 or q > hi + 0.2:
            hint = ("（q≈±π：零点很可能写偏了 180°）"
                    if abs(abs(q) - math.pi) < 0.3 else "")
            log(f"J{esc} q={q:+.3f} 超出软限 [{lo:+.3f},{hi:+.3f}]，"
                f"H/A 会被拒绝{hint}；请摆回正确零位后按该轴数字键写零",
                "WARN")


def handle_enabled_axes(bus, args):
    """检测 err=1 的轴：提示/弹窗失能整臂。返回 (ok, changed)。

    GUI 下 ui_input 会弹出「失能整臂 / 取消」对话框；CLI 下输入 DISABLE。
    --yes 时自动失能（自动化）。--takeover 时不失能，直接保持帧接管。
    """
    bus.poll(0.1)
    enabled = [i for i in bus.ids if bus.err.get(i) == 0x1]
    if not enabled:
        return True, False
    if args.takeover:
        log(f"整臂已使能（{', '.join(f'J{i}' for i in enabled)}），"
            f"--takeover：直接以保持帧接管。", "WARN")
        return True, False

    log(f"检测到已使能轴：{', '.join(f'J{i}' for i in enabled)}（err=1）。"
        f"本工具需要整臂失能后才能开始。", "ERROR")
    if args.yes:
        log("--yes：自动失能整臂。", "WARN")
        ans = "DISABLE"
    else:
        try:
            ans = ui_input(
                "机械臂已处于使能状态（err=1）。请先确认已支撑/托住机械臂，"
                "点击「失能整臂」后继续（或输入 DISABLE；回车中止）：")
        except EOFError:
            ans = ""
    if str(ans).strip().upper() != "DISABLE":
        log("未失能整臂，流程中止。", "ERROR")
        return False, False

    bus.disable_all()
    time.sleep(0.3)
    bus.poll(0.1)
    still = [i for i in bus.ids if bus.err.get(i) == 0x1]
    if still:
        log(f"失能后仍有使能轴：{', '.join(f'J{i}' for i in still)}，中止。",
            "ERROR")
        return False, False
    log("整臂已失能，继续流程。", "OK")
    return True, True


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
        # 电机只在被点名时回报状态；t_mos/t_coil 可能还没收到过。
        # 对过温码主动 0xCC 刷新一次，拿到当前温度再判断能不能清。
        need_temp = [i for i in bad if bus.err.get(i) in (0xB, 0xC)]
        for esc in need_temp:
            bus.link.send(0x7FF, refresh_cmd(esc))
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
                    log(f"J{esc} 过温 0x{err:X}"
                        f"（MOS {t_mos}℃ / 线圈 {t_coil}℃），需冷却后再试",
                        "ERROR")
                    continue
                log(f"J{esc} 报 0x{err:X}({ERR_TEXT[err]})，但实测 "
                    f"MOS {t_mos}℃/线圈 {t_coil}℃ 未达 "
                    f"{TEMP_CLEAR_LIMIT:g}℃；按锁存故障清一次", "WARN")
            control_cmd(bus.link, esc, CMD_CLEAR_ERR)
            time.sleep(0.02)
        deadline = time.monotonic() + 0.4
        while time.monotonic() < deadline:
            bus.poll(0)
            time.sleep(0.01)
        log(f"自动清障 {attempt + 1}/{retries}："
            + ", ".join(f"J{i}=0x{bus.err.get(i, -1):X}" for i in bad),
            "WARN")
    bus.poll(0)
    return [i for i in ids if bus.err.get(i) not in (0x0, 0x1, 0xD)]


def auto_clear_before_safety(bus, states, ids):
    """先自动清障，再用更新后的 err 做安全检查。"""
    bad = clear_faults(bus, ids)
    if bad:
        for esc in bad:
            log(f"J{esc}=0x{bus.err.get(esc, -1):X} 自动清障失败；"
                f"检查电源/急停/接线，必要时断电重启", "ERROR")
        return [(esc, "自动清障失败：检查电源/接线") for esc in bad]
    for esc in ids:
        if esc in states and esc in bus.err:
            states[esc]["err"] = bus.err[esc]
    return safety_check(states, ids)


def safety_check(states, ids):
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
            log(f"J{esc} 温度偏高（MOS {st['t_mos']}℃ / 线圈 {st['t_coil']}℃）",
                "WARN")
    return bad


# ══════════════════════════════════════════════════════════════════════════
# 运动：撞挡 / 回 q_zero
# ══════════════════════════════════════════════════════════════════════════
def _tick(bus, t_next):
    """睡到下一个控制拍；返回新的下一拍时刻（追帧不超过 3 拍）。"""
    now = time.monotonic()
    if now < t_next:
        time.sleep(t_next - now)
        return t_next + 1.0 / bus.hz
    return max(now, t_next) + 1.0 / bus.hz


def seek(bus, axis, side, kp, kd, tau_base, v_seek, settle_s=1.0):
    """朝 side（±1）推进目标轴，撞到硬限位后稳定 settle_s 秒再返回 q_stop。"""
    q = bus.q[axis]
    q_start = q
    target = q
    prog_ref = q
    integ = 0.0
    t0 = t_prev = t_last = time.monotonic()
    t_next = time.monotonic()
    while True:
        check_stop()
        now = time.monotonic()
        dt = min(max(now - t_prev, 0.0), 0.05)
        t_prev = now

        bus.poll(0.0)
        bus.check_fresh()
        q = bus.q[axis]

        target += side * max(v_seek * dt, 1e-4)
        if side * (target - q) > SEEK_LEAD:
            target = q + side * SEEK_LEAD
        e = side * (target - q)                 # 朝 dir 的误差（正）
        integ = max(-I_MAX, min(I_MAX, integ + KI * e * dt))

        bus.send_hold(target_esc=axis, q_target=target, kp=kp, kd=kd,
                      tau=side * (tau_base + integ))

        progressed = side * (q - prog_ref) > MOVE_EPS
        if progressed:
            prog_ref = q
        integ_full = integ >= I_MAX - 0.05
        if progressed or not integ_full:
            t_last = time.monotonic()
        if time.monotonic() - t_last > STALL_TIME:
            # 已触限：保持当前目标与推力，等 settle_s 秒让回弹/形变稳定，
            # 再取最后 0.2s 的平均角作为 q_stop（比瞬时值稳）。
            if settle_s > 0:
                log(f"J{axis} 已触限，稳定 {settle_s:g}s 后记录角度 …")
                t_end = time.monotonic() + settle_s
                samples = []
                t_settle = time.monotonic()
                while time.monotonic() < t_end:
                    check_stop()
                    bus.poll(0.0)
                    bus.check_fresh()
                    q = bus.q[axis]
                    bus.send_hold(target_esc=axis, q_target=target,
                                  kp=kp, kd=kd,
                                  tau=side * (tau_base + integ))
                    samples.append(q)
                    t_settle = _tick(bus, t_settle)
                if samples:
                    n = max(1, int(bus.hz * 0.2))
                    tail = samples[-n:]
                    return sum(tail) / len(tail)
            return q
        if time.monotonic() - t0 > SEEK_TIMEOUT:
            raise TimeoutError(
                f"J{axis} 朝 {side:+d} 巡视超时（走了 "
                f"{abs(q - q_start):.3f} rad）—— 没走到硬限位")
        t_next = _tick(bus, t_next)


def drive_to(bus, axis, q_des, rate, timeout=60.0):
    """限速把目标轴开到 q_des（其余轴按实测位保持）。返回最终 q。"""
    qt = bus.q[axis]
    kd = HOLD_GAIN[axis][1]
    t0 = time.monotonic()
    t_prev = time.monotonic()
    t_next = time.monotonic()
    stable = 0
    while time.monotonic() - t0 < timeout:
        check_stop()
        now = time.monotonic()
        dt = min(max(now - t_prev, 0.0), 0.05)
        t_prev = now
        d = q_des - qt
        step = rate * dt
        qt += max(-step, min(step, d))

        bus.poll(0.0)
        bus.check_fresh()
        # 位置环 PD：kp 取该轴保持刚度，kd 取保持 kd
        bus.send_hold(target_esc=axis, q_target=qt,
                      kp=HOLD_GAIN[axis][0], kd=kd, tau=0.0)

        q = bus.q[axis]
        if abs(q - q_des) < VERIFY_TOL and abs(qt - q_des) < 1e-3:
            stable += 1
            if stable >= max(10, int(bus.hz * 0.4)):
                return q
        else:
            stable = 0
        t_next = _tick(bus, t_next)
    raise TimeoutError(f"J{axis} 开到 q_zero={q_des:.4f} 超时（当前 {q:.4f}）")


# ══════════════════════════════════════════════════════════════════════════
# 写零点（0xFE 设零 + 0xAA 保存）
# ══════════════════════════════════════════════════════════════════════════
def set_zero_and_save(bus, esc, timeout=8.0):
    """单轴已失能后调用：0xFE 设零 → 0xAA 保存 Flash → 等恢复。

    全程只给其余 6 轴发 MIT 保持帧（不给 esc 发，它正在自复位），
    保证其余轴一直使能持位、不动。返回 (alive, ack)。
    """
    link = bus.link
    # 不能 drain(0.1)：其它轴 100ms 收不到保持帧会锁存 0xD
    bus.poll(0)
    link.frames.clear()
    for offset in MODE_OFFSETS:
        link.send(esc + offset, set_zero_frame())
        bus.hold_except(esc, seconds=0.03, check=False)
    bus.hold_except(esc, seconds=0.2, check=False)

    bus.save_acks.discard(esc)
    link.send(0x7FF, save_cmd(esc))
    t0 = time.monotonic()
    deadline = t0 + timeout
    t_next = time.monotonic()
    next_refresh = t0
    while time.monotonic() < deadline:
        check_stop()
        bus.poll(0)
        for other in bus.ids:
            if other == esc:
                continue
            hkp, hkd = HOLD_GAIN[other]
            bus.send_mit(other, bus.hold_targets[other], 0.0, hkp, hkd, 0.0)
        now = time.monotonic()
        if now >= next_refresh:
            # 达妙电机只对收到的帧回状态、不主动上报。0xFE 自复位恢复后
            # 必须主动发 0xCC 刷新才能确认 alive（否则会误报 8 秒无应答）。
            link.send(0x7FF, refresh_cmd(esc))
            next_refresh = now + 0.1
        if bus.t_rx.get(esc, 0.0) > t0:
            return True, esc in bus.save_acks
        t_next = _tick(bus, t_next)
    return False, esc in bus.save_acks


# ══════════════════════════════════════════════════════════════════════════
# 单轴流程
# ══════════════════════════════════════════════════════════════════════════
def run_axis(bus, axis, args):
    """单轴：撞挡 → 回 q_zero →（只失能该轴）0xFE+0xAA → 重新使能持位。

    整臂由 main 一次性使能并锁定 hold_targets；本函数只让目标轴运动，
    写零时也只失能该轴，其余 6 轴全程收保持帧、使能持位不动。
    """
    lo, hi = STOPS[axis]
    sides = SIDES[axis]
    kp, tau = PER_AXIS_GAIN[axis]
    kd = HOLD_GAIN[axis][1]
    if args.seek_kp is not None:
        kp = float(args.seek_kp)
    if args.tau_seek is not None:
        tau = float(args.tau_seek)

    log(f"===== J{axis}：挡块 [{lo:+.4f}, {hi:+.4f}]，方向 {sides}，"
        f"kp={kp:g} kd={kd:g} tau={tau:g} =====")

    not_enabled = [i for i in bus.ids if bus.err.get(i) != 0x1]
    if not_enabled:
        log(f"轴 {', '.join(f'J{i}' for i in not_enabled)} 未处于使能保持，"
            f"整臂必须全部使能持位才能继续。", "ERROR")
        return 2

    try:
        q_stops = {}
        for side in sides:
            tag = "+" if side > 0 else "−"
            log(f"J{axis} 朝 {tag} 挡块推进 …")
            t0 = time.monotonic()
            q_stop = seek(bus, axis, side, kp, kd, tau, args.v_seek,
                          settle_s=args.settle_s)
            q_stops[side] = q_stop
            log(f"  撞到 {tag} 挡 q_stop={q_stop:+.4f}"
                f"（{time.monotonic() - t0:.1f}s）", "OK")

        if len(q_stops) == 2:
            e = {s: q - (hi if s > 0 else lo) for s, q in q_stops.items()}
            for s, v in e.items():
                log(f"  e{' +' if s > 0 else '−'} = {v:+.4f} rad "
                    f"({math.degrees(v):+.2f}°)")
            diff = abs(e[+1] - e[-1])
            log(f"  双侧一致性 |e+ − e−| = {diff:.4f} rad "
                f"({math.degrees(diff):.2f}°)"
                + ("  ⚠ 超过 0.5°" if diff > 0.0087 else ""),
                "WARN" if diff > 0.0087 else "INFO")
            covered = (q_stops[+1] - q_stops[-1]) / (hi - lo)
            # 覆盖率仅作参考：实际机械行程与 URDF 名义挡块角不一定一致，
            # 不再据此判失败（2026-12-05 用户要求去掉该不可信判断）。
            log(f"  行程覆盖 URDF {covered * 100:.0f}%（仅供参考）")
            q_zero = (e[+1] + e[-1]) / 2.0
        else:
            # 单侧参考（J4）：撞到该侧硬限位后往回退 backoff，退到的位置即 q=0。
            s = next(iter(q_stops))
            backoff = math.radians(args.backoff_deg)
            q_zero = q_stops[s] - s * backoff
            urdf_side = hi if s > 0 else lo
            warn = ""
            if abs(backoff) < abs(urdf_side) - 1e-9:
                warn = (f"  ⚠ 退让角 {args.backoff_deg:g}° < URDF 该侧限位 "
                        f"{abs(math.degrees(urdf_side)):.2f}°")
            log(f"  单侧参考（{'+' if s > 0 else '−'} 挡）："
                f"q_stop={q_stops[s]:+.4f}，往里退 {args.backoff_deg:g}° → "
                f"q_zero={q_zero:+.4f}" + warn, "WARN" if warn else "INFO")
        log(f"  q_zero = {q_zero:+.4f} rad（当前电机坐标系）", "OK")

        log(f"J{axis} 开到 q_zero={q_zero:+.4f} …")
        q_at = drive_to(bus, axis, q_zero, args.v_seek)
        log(f"  已到位 q={q_at:+.4f}", "OK")

        if args.seek_only:
            log(f"--seek-only：不写电机零点；J{axis} 停在 q_zero 由电机持位。")
            return 0

        # 只失能当前轴：0xFE 覆盖零点 + 0xAA 写 Flash，不可逆。
        # 其余 6 轴由 set_zero_and_save 持续发 MIT 保持帧，使能持位不动。
        # 用户要求：回到 q_zero 后直接写入，不再人工判断/确认，只打印提醒。
        log(f"J{axis} 已到 q_zero，立即只失能该轴写零（其余 6 轴保持使能持位）"
            f"—— 该轴重力下垂请托住。", "WARN")

        bus.disable_axis(axis)
        log(f"J{axis} 已失能（其余 6 轴保持使能持位）—— 执行达妙 0xFE 设零 + "
            f"0xAA 保存 Flash（约 2~2.5s）…", "WARN")
        t0 = time.monotonic()
        alive, ack = set_zero_and_save(bus, axis, timeout=8.0)
        if not alive:
            log("0xFE/0xAA 后 8 秒内无应答。0xAA 应答常被电机自复位吞掉，"
                "不代表一定失败；但无法确认恢复，停止后续轴以防不一致。"
                "其余轴仍在使能持位；请断电重启后复核该轴零点，再重跑。", "ERROR")
            return 2
        log(f"0xFE/0xAA 已发出（{time.monotonic() - t0:.1f}s，"
            f"{'收到 0xAA 应答' if ack else '0xAA 应答被自复位吞掉，按恢复应答确认'}）",
            "OK")

        # 写零后该轴处于失能/自复位：用新零点（q≈0）作保持目标并重新使能
        # 零点已写入：目标是新零点 0，不是自复位期间下垂后的实测 q
        bus.hold_targets[axis] = 0.0
        if not bus.enable_axis(axis):
            log(f"J{axis} 写零后重新使能失败（其余 6 轴仍在保持）。", "ERROR")
            return 2
        bus.hold_except(None, seconds=0.3)
        q_after = bus.q.get(axis)
        ok = q_after is not None and abs(q_after) <= VERIFY_TOL
        shown = float("nan") if q_after is None else q_after
        log(f"0xFE 后 J{axis} q = {shown:+.4f}（应 ≈0）", "OK" if ok else "WARN")
        return 0 if ok else 1
    finally:
        # 正常完成时整臂保持使能交给下一轴/结束流程；异常时继续保持，
        # 等人工确认后再失能，不能直接掉臂。用户主动停止（D/Ctrl+C）
        # 不在这里二次确认，交给调用方一次性失能。
        exc = sys.exc_info()[1]
        if exc is not None and bus.controlling:
            if isinstance(exc, KeyboardInterrupt):
                log("已停止，整臂仍在保持。", "WARN")
            else:
                log("流程异常，整臂仍在保持；确认安全后失能。", "WARN")
                try:
                    _disable_with_prompt(bus, args, axis)
                except Exception:               # noqa: BLE001
                    try:
                        bus.disable_all()
                    except Exception:           # noqa: BLE001
                        pass




def _confirm_disable_prompt(bus, args, prompt):
    """等待人工确认失能；GUI 下等待期间仍持续发保持帧。"""
    # 能走到这里说明运动已经停止（D/异常）。必须清掉 STOP：否则 GUI 的
    # finish_hold 在等确认期间调 check_stop 会立刻再抛 KeyboardInterrupt，
    # 工作线程直接崩掉、整臂失去保持帧。清掉后由 [D] 的确认事件决定失能。
    STOP.clear()
    if UI is not None and hasattr(UI, "finish_hold"):
        UI.finish_hold(bus, prompt)
    elif not args.yes:
        try:
            ui_input(prompt)
        except EOFError:
            pass


def _disable_with_prompt(bus, args, axis=0):
    who = f"J{axis}" if axis else "机械臂"
    _confirm_disable_prompt(
        bus, args, f"{who} 仍使能保持中。失能前请托住，确认后失能：")
    bus.disable_all()
    log("已失能。", "WARN")


def _finish_hold(bus, args):
    """流程正常结束：整臂仍使能持位，提示托住后失能。"""
    if bus is None or not bus.controlling:
        return
    _confirm_disable_prompt(
        bus, args,
        "流程结束。整臂仍在使能持位；退出前请托住/支撑机械臂，确认后失能：")
    bus.disable_all()
    log("已失能整臂。", "WARN")


def wait_enter_holding(bus, exclude, prompt):
    """提示人工操作后等待 Enter；等待期间持续给除 exclude 外的轴发保持帧。

    不能用阻塞 input()：其余轴 2s 收不到 MIT 帧会 TIMEOUT 失能。
    等待期间还会每 100ms 给 exclude 发 0xCC 刷新（只读），并在终端单行
    显示它的实时角度，方便人手推到位。返回 True=收到 Enter；False=EOF。
    """
    if UI is not None and hasattr(UI, "wait_enter_holding"):
        return UI.wait_enter_holding(bus, exclude, prompt)
    print(prompt, flush=True)

    def _keep_and_show(exclude, next_refresh, next_show):
        now = time.monotonic()
        bus.poll(0)
        bus.check_fresh(exclude=exclude)
        for esc in bus.ids:
            if esc == exclude:
                continue
            hkp, hkd = HOLD_GAIN[esc]
            bus.send_mit(esc, bus.hold_targets[esc], 0.0, hkp, hkd, 0.0)
        if now >= next_refresh:
            bus.link.send(0x7FF, refresh_cmd(exclude))
            next_refresh = now + 0.1
        if now >= next_show:
            q = bus.q.get(exclude)
            err = bus.err.get(exclude)
            if q is not None and err is not None:
                print(f"\rJ{exclude} 当前角：q={q:+.4f} rad "
                      f"({math.degrees(q):+.1f}°)，err=0x{err:X}   ",
                      end="", flush=True)
            next_show = now + 0.5
        return next_refresh, next_show

    if os.name == "nt":
        import msvcrt
        t_next = time.monotonic()
        next_refresh = next_show = 0.0
        while True:
            check_stop()
            next_refresh, next_show = _keep_and_show(
                exclude, next_refresh, next_show)
            if msvcrt.kbhit():
                if msvcrt.getwch() in ("\r", "\n"):
                    print(flush=True)
                    return True
            t_next = _tick(bus, t_next)

    fd = sys.stdin.fileno()
    t_next = time.monotonic()
    next_refresh = next_show = 0.0
    while True:
        check_stop()
        next_refresh, next_show = _keep_and_show(
            exclude, next_refresh, next_show)
        r, _w, _x = select.select([fd], [], [], 0)
        if r:
            data = os.read(fd, 4096)
            print(flush=True)
            if not data:                    # EOF：绝不当作「已确认」
                return False
            if b"\n" in data or b"\r" in data:
                return True
        t_next = _tick(bus, t_next)


def manual_zero_axis(bus, axis, args):
    """单轴人工调零：只失能该轴 → 人手推到目标位置 → 0xFE+0xAA → 回零保持。

    运行前提：整臂处于使能持位。全程只失能 axis，其余 6 轴持续收 MIT
    保持帧、使能持位不动。J4 可推至末端水平，其他轴按需要推到位。
    """
    log(f"===== J{axis} 单轴手动调零（整臂保持，仅 J{axis} 失能）=====")

    bad = [i for i in bus.ids if i != axis and bus.err.get(i) != 0x1]
    if bad:
        log(f"其余轴未处于使能保持：{', '.join(f'J{i}' for i in bad)}，"
            f"取消 J{axis} 手动调零。", "ERROR")
        return 2

    bus.hold_except(axis, seconds=0.2)

    # 直接失能该轴，不再弹「即将失能」确认（2026-12-05 用户要求）。
    bus.disable_axis(axis)
    log(f"J{axis} 已失能（仅 J{axis}；其余 6 轴保持使能持位）。", "WARN")

    if not wait_enter_holding(
            bus, axis,
            f"请用手推动 J{axis} 关节到目标位置（J4 可推至末端水平/所需零位），"
            f"到位后按 Enter 写入零点（0xFE+0xAA）。写入后立即回零，"
            f"3 秒后自动失能整臂，请确认安全："):
        log(f"stdin 已关闭，无法等待人工推动 J{axis}；J{axis} 保持失能，"
            f"其余轴保持。", "ERROR")
        return 2

    t0 = time.monotonic()
    alive, ack = set_zero_and_save(bus, axis, timeout=8.0)
    if not alive:
        log(f"J{axis} 0xFE/0xAA 后 8 秒内无应答；J{axis} 保持失能，"
            f"其余轴仍在保持。", "ERROR")
        return 2
    log(f"J{axis} 0xFE/0xAA 已发出（{time.monotonic() - t0:.1f}s，"
        f"{'收到 0xAA 应答' if ack else '0xAA 应答被自复位吞掉，按恢复应答确认'}）",
        "OK")

    # 回零保持：以新零点（q≈0）为保持目标重新使能该轴
    # 零点已写入：目标是新零点 0，不是自复位期间下垂后的实测 q
    bus.hold_targets[axis] = 0.0
    if not bus.enable_axis(axis):
        log(f"J{axis} 设零后重新使能失败（其余轴仍在保持）。", "ERROR")
        return 2
    bus.hold_except(None, seconds=0.3)
    q_after = bus.q.get(axis)
    ok = q_after is not None and abs(q_after) <= VERIFY_TOL
    shown = float("nan") if q_after is None else q_after
    log(f"J{axis} 已设零并回零保持：q = {shown:+.4f}（应 ≈0）",
        "OK" if ok else "WARN")

    # 用户要求：写完零点回零后 3 秒自动失能整臂，不再等人工确认
    log(f"J{axis} 手动调零完成；3 秒后自动失能整臂，请确认安全。", "WARN")
    bus.hold_except(None, seconds=3.0)
    bus.disable_all()
    log("已自动失能整臂。", "WARN")
    return 0 if ok else 1


# ══════════════════════════════════════════════════════════════════════════
# 参数解析 / 主流程
# ══════════════════════════════════════════════════════════════════════════
def _parse_axes(args):
    if args.axis and args.axes:
        raise SystemExit("--axis 与 --axes 只能给一个")
    if args.axis:
        axs = [args.axis]
    elif args.axes:
        axs = [int(x) for x in args.axes.replace("，", ",").split(",") if x.strip()]
    else:
        axs = [7, 6, 5, 4, 3, 2, 1]
    bad = [a for a in axs if a not in range(1, 8)]
    if bad or not axs:
        raise SystemExit(f"关节号非法：{axs}")
    return axs


def parse_models(text, ids):
    models = dict(DEFAULT_MODELS)
    for part in (text or "").replace("，", ",").split(","):
        part = part.strip()
        if not part:
            continue
        try:
            k, v = part.split(":", 1)
            i = int(k)
            v = v.strip()
        except ValueError:
            raise SystemExit(f"--models 格式应为 轴:型号，如 3:DM4340P（收到 {part!r}）")
        if i not in ids:
            raise SystemExit(f"--models 指定了不参与本次的轴 J{i}")
        if v not in MODEL_LIMITS:
            raise SystemExit(f"未知型号 {v}（支持：{', '.join(MODEL_LIMITS)}）")
        models[i] = v
    return models


def main() -> int:
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

    ap = argparse.ArgumentParser(
        description="USB 转 CAN（SLCAN）直连电机总线自动贴挡标零："
                    "直发 MIT 帧撞挡 + 0xFE/0xAA 写零点，不经 STM32/SDK")
    ap.add_argument("--port", default="", help="SLCAN 串口（如 /dev/ttyACM0、COM5）；缺省交互选择")
    ap.add_argument("--list", action="store_true", help="列出串口后退出")
    ap.add_argument("--status", action="store_true", help="只读全轴状态后退出")
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--axis", type=int, choices=range(1, 8), metavar="1..7",
                   help="只标一根轴")
    g.add_argument("--axes", default="",
                   help="要标的轴及顺序，逗号分隔（默认 7,6,5,4,3,2,1）")
    ap.add_argument("--seek-only", action="store_true",
                    help="只撞限位、算 q_zero，不写电机零点")
    ap.add_argument("--yes", action="store_true",
                    help="跳过人工扶零等待/检查与结束失能确认"
                         "（写零本身不需要确认）")
    ap.add_argument("--takeover", action="store_true",
                    help="检测到 err=1（有程序在控制）时直接发保持帧接管"
                         "（不先失能；确认无其它控制源再用）")
    ap.add_argument("--manual-zero", type=int, default=0,
                    choices=range(0, 8), metavar="0..7",
                    help="只做单轴手动调零（1..7）：选中关节单独失能，人手推到"
                         "目标位置后设为零点并回零保持（0=关闭，不跑自动标定）")
    ap.add_argument("--seek-kp", type=float, default=None,
                    help="覆盖所有轴的触限帧 kp（默认按轴查表）")
    ap.add_argument("--tau-seek", type=float, default=None,
                    help="覆盖所有轴的基础前馈力矩 Nm（默认按轴查表）")
    ap.add_argument("--backoff-deg", type=float, default=5.0,
                    help="单侧参考（J4）退让角，默认 5°（撞正向限位后往里收 5°）")
    ap.add_argument("--v-seek", type=float, default=0.3,
                    help="推进与回零速度 rad/s（默认 0.3，可到 3.0）")
    ap.add_argument("--settle-s", type=float, default=1.0,
                    help="触限后稳定等待秒数再记录角度（默认 1.0；取最后 0.2s 平均）")
    ap.add_argument("--hz", type=float, default=50.0,
                    help="MIT 控制帧频率（默认 50Hz；115200 串口别超过 60）")
    ap.add_argument("--models", default="",
                    help="覆盖型号，如 3:DM4340P,5:DM4310P（默认按 litearm 7 轴表）")
    ap.add_argument("--serial-baud", type=int, default=SERIAL_BAUD,
                    help="SLCAN 串口侧波特率（默认 115200）")
    ap.add_argument("--bitrate", default=CAN_BITRATE,
                    choices=["S0", "S1", "S2", "S3", "S4", "S5", "S6", "S7", "S8"],
                    help="CAN 速率码（默认 S8=1Mbps）")
    ap.add_argument("--timeout", type=float, default=0.4,
                    help="单次状态读取超时秒数（默认 0.4）")
    args = ap.parse_args()

    if args.list:
        ports = list_ports()
        if not ports:
            print("未找到串口设备。", flush=True)
            return 1
        for dev in ports:
            ver = probe_slcan(dev, args.serial_baud)
            print(f"{dev}  {('SLCAN: ' + ver) if ver else '非 SLCAN / 无应答'}",
                  flush=True)
        return 0

    if args.manual_zero and (args.axis or args.axes):
        return error("--manual-zero 与 --axis/--axes 不能同时用")
    try:
        axes = _parse_axes(args)
    except SystemExit as exc:
        return error(str(exc))
    models = parse_models(args.models, axes)

    if args.hz < 10 or args.hz > 200:
        return error(f"--hz 需在 10..200 之间（收到 {args.hz}）")

    banner("USB-CAN 自动贴挡标零（不经 STM32/SDK）", {
        "轴顺序": " → ".join(f"J{a}" for a in axes),
        "模式": ("只读状态" if args.status else
                 f"J{args.manual_zero} 单轴手动调零" if args.manual_zero else
                 "只寻位（不写零点）" if args.seek_only else "写电机 Flash 零点"),
        "链路": f"SLCAN {args.bitrate}（{BITRATE_NAME.get(args.bitrate, '?')}bps）",
        "控制帧率": f"{args.hz:g}Hz",
        "型号": ", ".join(f"J{i}:{models[i]}" for i in axes),
    })
    log("前提：机械臂已由支架/工装支撑（脚本会整臂使能并锁位）；"
        "外部 USB-CAN 直连电机总线；STM32 固件/其它上位机不得同时控制电机。",
        "WARN")
    log("整臂一次性使能并锁定当前位姿：标定中只有当前轴运动，其余轴保持"
        "使能持位；写零点时也只失能当前轴。", "INFO")
    log("建议先给机械臂断电重启再运行：0xAA 会把电机 RAM 里的运行参数一并固化。",
        "WARN")
    log("串口不能被 slcand / 上位机同时占用。", "INFO")

    try:
        port = choose_port(args)
    except KeyboardInterrupt:
        log("已取消。")
        return 130
    if not port:
        return 2

    link = None
    bus = None
    try:
        link = SlcanLink(port, args.bitrate, args.serial_baud)
        link.open()
        log(f"已打开 {port}（{args.bitrate}）。SLCAN 版本应答："
            f"{link.version or '无'}；发送 NAK 计数：{link.naks}", "OK")
        if link.naks:
            log(f"SLCAN 返回 {link.naks} 次 NAK，检查模块是否支持 S8/"
                f"是否已打开通道。", "WARN")

        all_ids = [1, 2, 3, 4, 5, 6, 7]
        bus = ArmBus(link, all_ids, dict(DEFAULT_MODELS), args.hz)
        bus.models.update(models)

        # 1. 读初始状态
        states = read_states(link, all_ids, bus.models, args.timeout, retries=4)
        missing = [i for i in all_ids if i not in states]
        print_states(states, all_ids, bus.models)
        if missing:
            log(f"读不到反馈的轴：{', '.join('J%d' % i for i in missing)}。"
                f"请检查：CAN_H/CAN_L 接线、120Ω 终端电阻、电机供电、"
                f"ID 是否为 {'/'.join(map(str, missing))}。", "ERROR")
            return 2
        log("全部轴状态读取完成。", "OK")
        if any(states[i]["err"] == 0xD for i in all_ids):
            log("部分轴 err=0xD（通讯超时锁存）：失能空闲时的常见状态码。",
                "INFO")

        if args.status:
            log("--status：只读模式，未写入任何零点。")
            return 0

        # 整臂一次性使能并锁定当前位姿：之后只有正在标的那根轴会动，
        # 其余轴全程 MIT 保持帧持位（写零时也不整臂失能）。
        bus.q = {i: states[i]["q"] for i in states}
        bus.err = {i: states[i]["err"] for i in states}
        bus.t_rx = {i: time.monotonic() for i in states}

        # 若整臂已使能（err=1）：弹窗/提示，确认后失能整臂再继续
        ok, changed = handle_enabled_axes(bus, args)
        if not ok:
            return 2
        if changed:
            states = read_states(link, all_ids, bus.models, args.timeout,
                                 retries=3)
            if len(states) < len(all_ids):
                log("失能后状态读取不全，中止。", "ERROR")
                return 2
            bus.q = {i: states[i]["q"] for i in states}
            bus.err = {i: states[i]["err"] for i in states}
            bus.t_rx = {i: time.monotonic() for i in states}
            print_states(states, all_ids, bus.models)

        # 安全前置检查覆盖全部 7 轴（整臂一旦使能就全部持位）。
        bad = safety_check(states, all_ids)
        if bad and not args.takeover:
            for esc, reason in bad:
                log(f"J{esc}：{reason}", "ERROR")
            log("安全前置检查未通过，未做任何运动。", "ERROR")
            return 2
        if bad:
            log("--takeover：带故障轴不先失能，直接发保持帧接管；"
                "请确认 STM32 固件/其它上位机未在控制总线。", "WARN")

        # 安全步骤：先让人把机械臂扶到近零点，再使能并锁位
        bus.latch_hold()
        if not bus.ensure_enabled():
            log("整臂使能未确认（7 轴 err 未全为 1），中止（未做任何运动）。",
                "ERROR")
            _disable_with_prompt(bus, args, 0)
            return 2
        log("整臂已使能并锁定当前位姿持位；标定过程中只有当前轴会动。", "OK")

        # 单轴人工调零模式：不跑自动标定，只处理指定关节
        if args.manual_zero:
            axis = int(args.manual_zero)
            rc = manual_zero_axis(bus, axis, args)
            _finish_hold(bus, args)
            if rc == 0:
                return result(True, f"J{axis} 单轴手动调零完成")
            return result(False, f"J{axis} 单轴手动调零未完成（返回码 {rc}）")

        # 2. 逐轴自动标零
        results: dict[int, int] = {}
        for axis in axes:
            rc = run_axis(bus, axis, args)
            results[axis] = rc
            if args.seek_only:
                detail = "只寻位，未写零点" if rc == 0 else (
                    "寻位未完成" if rc == 1 else "失败，已中止后续轴")
            else:
                detail = "零点已写入" if rc == 0 else (
                    "未写零点或验证未通过" if rc == 1 else "失败，已中止后续轴")
            step(f"J{axis} 自动标零", rc == 0, detail)
            if rc == 2:
                log(f"J{axis} 中止，停止后续轴。", "ERROR")
                break

        # 3. 收尾：整臂仍使能持位，退出前提示托住再失能
        _finish_hold(bus, args)

        skipped = [a for a in axes if a not in results]
        summary = "  ".join(
            f"J{a}={'OK' if rc == 0 else 'FAIL' if rc == 2 else '未写'}"
            for a, rc in sorted(results.items()))
        if skipped:
            summary += f"  跳过：{', '.join(f'J{a}' for a in skipped)}"
        bad_axes = [a for a, rc in results.items() if rc == 2]
        not_done = [a for a, rc in results.items() if rc == 1]
        if bad_axes:
            return result(False, f"存在失败轴：{summary}")
        if not_done:
            return result(False, f"有轴未写零点：{summary}")
        if skipped:
            return result(False, f"有轴被跳过：{summary}")
        return result(True, f"全部完成：{summary}")
    except KeyboardInterrupt:
        log("已中断。", "WARN")
        if bus is not None and bus.controlling:
            _disable_with_prompt(bus, args, 0)
        return 130
    except Exception as exc:                    # noqa: BLE001
        if bus is not None and bus.controlling:
            log("流程异常，整臂仍在保持；确认安全后失能。", "WARN")
            try:
                _disable_with_prompt(bus, args, 0)
            except Exception:                   # noqa: BLE001
                pass
        return error(f"{exc.__class__.__name__}: {exc}")
    finally:
        if link is not None:
            try:
                link.close()
            except Exception:                   # noqa: BLE001
                pass


if __name__ == "__main__":
    raise SystemExit(main())
