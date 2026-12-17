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
    0x0: "失能", 0x1: "已使能", 0x7: "固件关节故障锁存", 0x8: "过压",
    0x9: "欠压", 0xA: "过流", 0xB: "MOS 过温", 0xC: "线圈过温",
    0xD: "通讯超时(空闲锁存)", 0xE: "过载",
}
ERR_FW_FAULT = 0x7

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
# 固件链路：STM32 USB CDC + litearm-python SDK
#
# 底层不再直接收发达妙 CAN 帧：
#   · 状态读回       → 固件 100Hz 状态流 (arm.get_state())
#   · MIT 控制量下发 → CMD_MOVE_MIT_ALL 0x05 (arm.send_mit_all)
#   · 使能/失能/清错 → 0x10 / 0x11 / 0x13 (arm.enable/disable/clear_faults)
#   · 软限位放宽     → CMD_SET_JOINT_LIMITS 0x23 (RAM-only，不调 0x25)
#   · 电机写零点     → CMD_MOTOR_ZERO 0x0C (arm.motor_zero，固件代发 0xFE+0xAA)
#
# 对上层保持原类名/函数名/返回结构（usbcan_zero_gui.py 与标定流程零改动）。
# ══════════════════════════════════════════════════════════════════════════
CDC_VID = 0x1D50
CDC_PID = 0x606F
FW_MIN_VERSION = (1, 14, 2)   # 0x0C 电机标零 + 0x23 放宽软限位到 ±PMAX


def _import_litearm():
    import litearm
    return litearm


def _msg_value(msg):
    """兼容 SDK 的 Msg 信封与离线假对象。"""
    if msg is None:
        return None
    return getattr(msg, "value", msg)


def _fmt_exc(exc):
    try:
        from litearm.errors import describe_exc
        text = describe_exc(exc)
        parts = [str(getattr(text, k, "") or "")
                 for k in ("code", "title", "cause", "action")]
        msg = " ".join(p for p in parts if p).strip()
        if msg:
            return msg
    except Exception:
        pass
    return f"{exc.__class__.__name__}: {exc}"


def _state_to_err(st, idx, joint, soft_off=False):
    """把固件状态映射回上层认识的电机 err 码。

    固件的关节级故障锁存在 RobotState.joint_fault / mode=EMERGENCY；上层
    safety_check/check_fresh 只看 bus.err，所以这里映射成 ERR_FW_FAULT，
    让原有安全检查链照常拦截。soft_off 轴（单轴零力矩模式）对外报 0。
    """
    err = int(getattr(joint, "err", 0) or 0)
    fw_fault = bool(int(getattr(st, "joint_fault", 0) or 0) & (1 << idx))
    mode = str(getattr(st, "mode_name", "") or "")
    if fw_fault and err in (0x0, 0x1, 0xD):
        err = ERR_FW_FAULT
    elif mode == "EMERGENCY" and err in (0x0, 0x1, 0xD):
        err = ERR_FW_FAULT
    if soft_off and err in (0x0, 0x1, 0xD) and not fw_fault and mode != "EMERGENCY":
        err = 0x0
    return err


def _states_from_robot_state(st, ids, soft_off=(), map_fw_fault=True):
    out = {}
    if st is None:
        return out
    joints = getattr(st, "joints", None) or []
    n = len(joints)
    soft = set(soft_off or ())
    for esc in ids:
        idx = int(esc) - 1
        if idx < 0 or idx >= n:
            continue
        j = joints[idx]
        if map_fw_fault:
            err = _state_to_err(st, idx, j, esc in soft)
        else:
            err = int(getattr(j, "err", 0) or 0)
        out[esc] = {
            "esc": esc,
            "mst": 0x10 + esc,
            "err": err,
            "q_u": 0,
            "dq_u": 0,
            "tau_u": 0,
            "t_mos": int(round(float(getattr(j, "t_mos", 0.0) or 0.0))),
            "t_coil": int(round(float(getattr(j, "t_coil", 0.0) or 0.0))),
            "q": float(getattr(j, "q", 0.0)),
            "dq": float(getattr(j, "dq", 0.0)),
            "tau": float(getattr(j, "tau", 0.0)),
        }
    return out


class SlcanLink:
    """历史类名保留（main/GUI 沿用）；内部是 STM32 USB CDC + litearm SDK。"""

    def __init__(self, device, bitrate=CAN_BITRATE, serial_baud=SERIAL_BAUD):
        self.device = device
        self.bitrate = bitrate            # 仅兼容旧签名，底层不使用
        self.serial_baud = serial_baud    # 仅兼容旧签名，底层不使用
        self.frames = collections.deque()
        self.version = ""
        self.acks = 0
        self.naks = 0
        self.arm = None
        self.closed = True
        self._orig_limits = {}
        self._widened = set()
        self._buses = []

    # ── 兼容旧 SLCAN 接口（无实际 SLCAN 语义）──
    def pump(self, timeout=0.0):
        if timeout and timeout > 0:
            time.sleep(min(float(timeout), 0.05))

    def drain(self, seconds=0.05):
        if seconds and seconds > 0:
            time.sleep(min(float(seconds), 0.05))

    def query_version(self):
        return self.version

    def send(self, can_id, data):
        # 仅保留“刷新”这条旧调用为 no-op：固件 100Hz 状态流持续上报。
        if can_id == 0x7FF and len(data) >= 3 and data[2] == CMD_REFRESH:
            return
        raise RuntimeError(
            f"底层已改用 STM32 固件接口，不再直接发送 CAN 帧（id=0x{int(can_id):X}）")

    def open(self):
        pa = _import_litearm()
        arm = pa.Arm(port=(self.device or None), min_firmware=FW_MIN_VERSION)
        arm.connect()
        self.arm = arm
        self.closed = False
        self.version = arm.firmware or ""
        try:
            self._widen_limits()
        except Exception:
            try:
                self._restore_limits()
            except Exception:
                pass
            try:
                arm.close()
            except Exception:
                pass
            self.arm = None
            self.closed = True
            raise
        return self

    def _widen_limits(self):
        """RAM 内把 7 轴软限位一次性放宽到 ±PMAX（不调 save_params/0x25）。"""
        arm = self.arm
        params = arm.params
        for idx in range(7):
            p = _msg_value(params.get_joint_param(idx))
            if p is None:
                raise RuntimeError(f"读取 J{idx + 1} 软限位失败")
            self._orig_limits[idx] = (float(p.q_min), float(p.q_max))
        for idx in range(7):
            params.set_joint_limits(idx, -1e6, 1e6)
            p = _msg_value(params.get_joint_param(idx))
            if p is None:
                raise RuntimeError(f"回读 J{idx + 1} 放宽后的软限位失败")
            if not (p.q_min <= -12.0 and p.q_max >= 12.0):
                raise RuntimeError(
                    f"J{idx + 1} 固件 0x23 放宽未生效（读回 [{p.q_min:.3f}, {p.q_max:.3f}]）："
                    f"固件需支持 0x23 放宽软限位（≥Litearm1.14.2）")
            self._widened.add(idx)

    def _restore_limits(self):
        if self.arm is None or not self._widened:
            return
        for idx in sorted(self._widened):
            lo, hi = self._orig_limits.get(idx, (None, None))
            if lo is None:
                continue
            try:
                self.arm.params.set_joint_limits(idx, lo, hi)
            except Exception as exc:
                log(f"J{idx + 1} 固件软限位恢复失败（原值 [{lo:.4f}, {hi:.4f}]）："
                    f"{_fmt_exc(exc)}；固件 RAM 仍为放宽值（未调 0x25 未落 Flash），"
                    f"请把该轴移回原限位内后重连恢复，或断电重启", "WARN")
        self._widened.clear()

    def close(self):
        for bus in list(self._buses):
            try:
                bus.stop()
            except Exception:
                pass
        self._buses = []
        if self.arm is not None:
            try:
                self._restore_limits()
            except Exception as exc:
                log(f"恢复固件软限位异常：{_fmt_exc(exc)}", "WARN")
            try:
                self.arm.close()
            except Exception:
                pass
            self.arm = None
        self.closed = True


# ══════════════════════════════════════════════════════════════════════════
# 兼容旧底层辅助函数（refresh_cmd 被 GUI/main 的刷新调用引用）
# ══════════════════════════════════════════════════════════════════════════
def refresh_cmd(esc):
    return bytes([esc & 0xFF, 0x00, CMD_REFRESH, 0, 0, 0, 0, 0])


def save_cmd(esc):
    return bytes([esc & 0xFF, 0x00, CMD_SAVE, 0x01, 0, 0, 0, 0])


def set_zero_frame():
    return b"\xff" * 7 + bytes([CMD_SET_ZERO])


def control_cmd(link, can_id, cmd):
    """旧底层控制命令入口 → 固件 SDK 对应方法。"""
    arm = getattr(link, "arm", None)
    if arm is None:
        raise RuntimeError("固件未连接")
    if cmd == CMD_CLEAR_ERR:
        st = _msg_value(arm.get_state(refresh=False))
        if st is not None and str(getattr(st, "mode_name", "")) == "EMERGENCY":
            arm.reset()
        else:
            arm.clear_faults()
    elif cmd == CMD_ENABLE:
        arm.enable()
    elif cmd == CMD_DISABLE:
        arm.disable()
    elif cmd == CMD_REFRESH:
        return
    elif cmd == CMD_SET_ZERO:
        raise RuntimeError("设零请经固件 CMD_MOTOR_ZERO 0x0C（不再直接发 0xFE）")
    elif cmd == CMD_SAVE:
        raise RuntimeError("写 Flash 由固件 0x0C 内部完成（不再直接发 0xAA）")
    else:
        raise RuntimeError(f"不支持的底层控制命令 0x{int(cmd):02X}")


def read_states(link, ids, models, timeout=0.4, retries=3):
    """从固件状态流读全轴状态，返回与旧实现相同结构的 {esc: state}。"""
    arm = getattr(link, "arm", None)
    if arm is None:
        return {}
    got = {}
    tmo = max(0.2, float(timeout))
    for _attempt in range(max(1, retries)):
        st = None
        try:
            st = _msg_value(arm.get_state(refresh=True, timeout=tmo))
        except Exception:
            st = None
        if st is None:
            try:
                st = _msg_value(arm.get_state(refresh=False))
            except Exception:
                st = None
        if st is not None:
            got.update(_states_from_robot_state(st, ids, map_fw_fault=False))
        if all(i in got for i in ids):
            break
        time.sleep(0.05)
    return got


# ══════════════════════════════════════════════════════════════════════════
# 总线封装：固件状态快照 + MIT_ALL 下发布缓冲（50Hz 发送线程）
# ══════════════════════════════════════════════════════════════════════════
class ArmBus:
    def __init__(self, link, ids, models, hz):
        self.link = link
        self.ids = list(ids)
        self.models = models
        self.hz = float(hz)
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
            check_stop()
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
            t_next = _tick(self, t_next)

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
                        log(f"固件失能命令失败：{_fmt_exc(exc)}", "WARN")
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
            log(f"整臂使能失败：{_fmt_exc(exc)}", "ERROR")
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
            log("整臂使能后仍有轴未就绪：" + ", ".join(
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
            log(f"清故障命令失败：{_fmt_exc(exc)}", "WARN")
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
            log("使能后仍有轴未就绪：" + ", ".join(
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
                log("整臂使能失败：" + ", ".join(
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
# 设备枚举 / 选择（STM32 USB CDC，VID:PID 1D50:606F）
# ══════════════════════════════════════════════════════════════════════════
def _serial_port_infos():
    try:
        from serial.tools import list_ports as _lp
        return list(_lp.comports())
    except Exception:
        return []


def list_ports():
    infos = _serial_port_infos()
    cdc = sorted(str(p.device) for p in infos
                 if getattr(p, "vid", None) == CDC_VID
                 and getattr(p, "pid", None) == CDC_PID)
    if cdc:
        return cdc
    devs = []
    for p in infos:
        d = str(p.device)
        up = d.upper()
        if ("TTYACM" in up or "TTYUSB" in up or "/CU.USB" in up
                or up.startswith("COM") or "/DEV/CU." in up):
            devs.append(d)
    if devs:
        return sorted(set(devs))
    if os.name != "nt":
        out = set()
        for pat in ("/dev/ttyACM*", "/dev/ttyUSB*", "/dev/cu.usb*", "/dev/tty.usb*"):
            out.update(glob.glob(pat))
        return sorted(out)
    return []


def probe_slcan(device, serial_baud=SERIAL_BAUD):
    """探测串口是否为 litearm STM32 CDC 固件设备。"""
    for p in _serial_port_infos():
        if str(p.device) == str(device):
            vid = getattr(p, "vid", None)
            pid = getattr(p, "pid", None)
            if vid == CDC_VID and pid == CDC_PID:
                return f"CDC {vid:04X}:{pid:04X}"
            return None
    return None


def choose_port(args):
    """--port 直接用；否则枚举 STM32 CDC + 交互选择。返回设备路径或 None。"""
    if args.port:
        return args.port

    ports = list_ports()
    if not ports:
        log("没有找到串口设备。请确认机械臂 STM32 USB CDC 已插好。", "ERROR")
        return None

    print("扫描串口（检测 STM32 CDC 1D50:606F）：", flush=True)
    hits = []
    for dev in ports:
        ver = probe_slcan(dev, args.serial_baud)
        if ver:
            hits.append(dev)
            print(f"  [CDC] {dev}  {ver}", flush=True)
        else:
            print(f"  [ ? ] {dev}  非 STM32 CDC 固件设备", flush=True)

    if not hits:
        log("没有检测到 STM32 CDC 固件设备（VID:PID 1D50:606F）。"
            "本工具不再使用 USB-SLCAN 模块；可用 --port 手动指定固件串口。", "WARN")
        if args.yes or not sys.stdin.isatty():
            return None
        try:
            ans = ui_input("可直接输入串口路径（如 /dev/ttyACM0，回车退出）：").strip()
        except EOFError:
            return None
        return ans or None
    if len(hits) == 1:
        log(f"使用唯一检测到的固件设备：{hits[0]}", "OK")
        return hits[0]

    print("检测到多个固件设备，请选择：", flush=True)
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
# 写零点（固件 CMD_MOTOR_ZERO 0x0C；固件内部代发 0xFE + 0xAA）
# ══════════════════════════════════════════════════════════════════════════
def set_zero_and_save(bus, esc, timeout=8.0):
    """单轴已“逻辑失能”后调用：固件 0x0C 设零 + 写电机 Flash。

    固件 0x0C 要求整臂处于失能态（固件只有整臂失能命令），所以这里先停发送
    并以 arm.disable() 整臂失能 -> motor_zero([esc-1])（延迟 ACK ~2.0-2.5s）
    -> 返回 (alive, ack)。调用方随后 enable_axis 会重新整臂使能并恢复持位。
    """
    arm = getattr(bus.link, "arm", None)
    if arm is None:
        return False, False
    with bus._arm_lock:
        bus._sending = False
        bus._dirty.clear()
        try:
            arm.disable()
        except Exception as exc:
            log(f"J{esc} 写零前固件失能失败：{_fmt_exc(exc)}", "ERROR")
            return False, False
    # 等状态帧确认已失能
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        bus.poll(0)
        st = bus._fw_state
        if st is not None and not getattr(st, "enabled", False):
            break
        time.sleep(0.01)
    # 0x0C：延迟 ACK；报错/超时不自动重试（可能在已移动的新姿态二次置零）
    try:
        arm.motor_zero([int(esc) - 1], timeout=max(5.0, float(timeout)))
    except Exception as exc:
        log(f"J{esc} 固件 0x0C 标零失败：{_fmt_exc(exc)}", "ERROR")
        bus.controlling = False
        return False, False
    ack = True
    # 固件 Z_COMMIT 已 ctrl_reset()；等复位后的状态帧恢复
    st0 = bus._fw_state
    seq0 = getattr(st0, "seq", None) if st0 is not None else None
    alive = False
    deadline = time.monotonic() + max(1.0, float(timeout))
    while time.monotonic() < deadline:
        check_stop()
        bus.poll(0)
        st = bus._fw_state
        if st is not None:
            seq = getattr(st, "seq", None)
            if seq is not None and seq != seq0:
                alive = True
                break
        time.sleep(0.01)
    if alive:
        # 探针恢复后给电机一点回帧时间，再让上层 enable_axis 重新使能
        time.sleep(0.05)
        bus.poll(0)
    else:
        bus.controlling = False
    return alive, ack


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
