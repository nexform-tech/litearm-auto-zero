"""Firmware link, SDK state mapping and serial-port discovery."""

from __future__ import annotations

import glob
import math
import os
import re
import time
from typing import Callable

from .constants import (
    CDC_PID,
    CDC_VID,
    ERR_FW_FAULT,
    FW_MIN_VERSION,
    SERIAL_BAUD,
)
from .errors import FirmwareTooOldError, ZeroingError

#: 恢复软限位后回读确认的容差（rad）；原值与回读相差超过它就不算恢复成功。
RESTORE_TOL = 1e-3


def _checked_limits(p, idx):
    """校验 get_joint_param 回读属于该轴且为有限值、下限小于上限。"""
    if p is None or getattr(p, "idx", None) != idx:
        return None
    try:
        lo = float(p.q_min)
        hi = float(p.q_max)
    except (AttributeError, TypeError, ValueError):
        return None
    if not (math.isfinite(lo) and math.isfinite(hi)) or not (lo < hi):
        return None
    return lo, hi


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


def firmware_version(arm) -> tuple[int, int, int] | None:
    """Read the connected firmware version as a 3-tuple, or ``None``."""
    raw = getattr(arm, "fw_version", None)
    if isinstance(raw, (tuple, list)) and len(raw) >= 3:
        try:
            return tuple(int(x) for x in raw[:3])
        except (TypeError, ValueError):
            pass
    text = str(getattr(arm, "firmware", "") or "")
    match = re.search(r"(\d+)\.(\d+)\.(\d+)", text)
    if not match:
        return None
    return tuple(int(x) for x in match.groups())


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


class FirmwareLink:
    """STM32 USB CDC link through ``litearm`` with RAM-only limit widening.

    Pass ``port`` to open a new SDK connection, or pass an existing ``arm`` to
    reuse the caller's connection. An injected arm is never closed here.
    """

    def __init__(self, port=None, *, arm=None, min_firmware=FW_MIN_VERSION,
                 log: Callable[[str, str], None] | None = None):
        self.port = port
        self.arm = arm
        self.min_firmware = tuple(min_firmware)
        self.version = getattr(arm, "firmware", "") if arm is not None else ""
        self.acks = 0
        self.naks = 0
        self.closed = arm is None
        self._owns_arm = False
        self._orig_limits: dict[int, tuple[float, float]] = {}
        self._widened: set[int] = set()
        self._buses = []
        self.log = log or (lambda _text, _level="INFO": None)

    def open(self):
        if self.arm is None and self._widened:
            names = ", ".join(f"J{j}" for j in self.pending_restore())
            raise ZeroingError(
                "limits_restore_unconfirmed",
                f"previous connection still has unconfirmed RAM soft limits "
                f"({names}); restore on the same arm or power-cycle before "
                f"opening a new connection")
        if self.arm is None:
            pa = _import_litearm()
            arm = pa.Arm(port=(self.port or None),
                         min_firmware=self.min_firmware)
            arm.connect()
            self.arm = arm
            self._owns_arm = True
        self.closed = False
        self.version = getattr(self.arm, "firmware", "") or ""
        try:
            self._check_firmware()
            self._widen_limits()
        except Exception:
            try:
                self._restore_limits()
            except Exception:
                pass
            if self._owns_arm:
                try:
                    self.arm.close()
                except Exception:
                    pass
                self.arm = None
            self.closed = True
            raise
        return self

    def _check_firmware(self):
        current = getattr(self.arm, "fw_version", None)
        version = None
        if isinstance(current, (tuple, list)) and len(current) >= 3:
            try:
                version = tuple(int(x) for x in current[:3])
            except (TypeError, ValueError):
                version = None
        if version is None:
            version = firmware_version(self.arm)
        if version is None or version < self.min_firmware:
            raise FirmwareTooOldError(self.version, self.min_firmware)

    def _widen_limits(self):
        """RAM 内把 7 轴软限位一次性放宽到 ±PMAX（不调 save_params/0x25）。"""
        arm = self.arm
        params = arm.params
        for idx in range(7):
            if idx in self._widened:
                # 上一轮恢复未确认的轴：保留最初的原值，不能把放宽后的 ±1e6 当原限位
                continue
            orig = _checked_limits(_msg_value(params.get_joint_param(idx)), idx)
            if orig is None:
                raise RuntimeError(
                    f"读取 J{idx + 1} 软限位失败（回读无效或关节号不匹配）")
            self._orig_limits[idx] = orig
        for idx in range(7):
            # 先纳入回滚范围：写入成功但回读失败/抛错时，异常路径仍要恢复这一轴
            self._widened.add(idx)
            params.set_joint_limits(idx, -1e6, 1e6)
            limits = _checked_limits(
                _msg_value(params.get_joint_param(idx)), idx)
            if limits is None:
                raise RuntimeError(
                    f"回读 J{idx + 1} 放宽后的软限位失败（回读无效或关节号不匹配）")
            if not (limits[0] <= -12.0 and limits[1] >= 12.0):
                raise RuntimeError(
                    f"J{idx + 1} 固件 0x23 放宽未生效（读回 [{limits[0]:.3f}, {limits[1]:.3f}]）："
                    f"固件需支持 0x23 放宽软限位（≥Litearm1.14.2）")

    def _restore_limits(self) -> list[int]:
        """逐轴恢复并回读确认；未确认轴保留原值和待恢复记录，返回其 1 基关节号。"""
        if not self._widened:
            return []
        if self.arm is None:
            return self.pending_restore()
        params = self.arm.params
        for idx in sorted(self._widened):
            orig = self._orig_limits.get(idx)
            if orig is None:
                self.log(
                    f"J{idx + 1} 缺少固件软限位原值记录，无法恢复；请断电重启", "WARN")
                continue
            lo, hi = orig
            try:
                params.set_joint_limits(idx, lo, hi)
                limits = _checked_limits(
                    _msg_value(params.get_joint_param(idx)), idx)
                if limits is None:
                    raise RuntimeError(
                        f"回读 J{idx + 1} 恢复后的软限位无效或关节号不匹配")
                if (abs(limits[0] - lo) > RESTORE_TOL
                        or abs(limits[1] - hi) > RESTORE_TOL):
                    raise RuntimeError(
                        f"读回 [{limits[0]:.4f}, {limits[1]:.4f}] 与原值不一致")
            except Exception as exc:
                self.log(
                    f"J{idx + 1} 固件软限位恢复未确认（原值 [{lo:.4f}, {hi:.4f}]）："
                    f"{_fmt_exc(exc)}；保留待恢复记录（固件 RAM 可能仍为放宽值，"
                    f"未调 0x25 未落 Flash）；请把该轴移回原限位内后重连恢复，或断电重启",
                    "WARN")
                continue
            self._widened.discard(idx)
            self._orig_limits.pop(idx, None)
        return self.pending_restore()

    def restore_limits(self) -> list[int]:
        """恢复 RAM 软限位（不落 Flash）；返回仍未确认恢复的 1 基关节号。"""
        return self._restore_limits()

    def pending_restore(self) -> list[int]:
        """仍未确认恢复的 RAM 软限位对应的 1 基关节号。"""
        return sorted(idx + 1 for idx in self._widened)

    def close(self):
        for bus in list(self._buses):
            try:
                bus.stop()
            except Exception:
                pass
        self._buses = []
        if self.arm is not None:
            try:
                pending = self._restore_limits()
                if pending:
                    self.log(
                        "关闭连接时 RAM 软限位恢复未确认: "
                        + ", ".join(f"J{j}" for j in pending), "WARN")
            except Exception as exc:
                self.log(f"恢复固件软限位异常：{_fmt_exc(exc)}", "WARN")
            if self._owns_arm:
                try:
                    self.arm.close()
                except Exception:
                    pass
                self.arm = None
        self.closed = True


def read_states(link, ids, models=None, timeout=0.4, retries=3):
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
    del serial_baud
    for p in _serial_port_infos():
        if str(p.device) == str(device):
            vid = getattr(p, "vid", None)
            pid = getattr(p, "pid", None)
            if vid == CDC_VID and pid == CDC_PID:
                return f"CDC {vid:04X}:{pid:04X}"
            return None
    return None
