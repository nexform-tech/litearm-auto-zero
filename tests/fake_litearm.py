"""离线假 litearm SDK：用于验证固件底层适配（不接真机）。"""
from __future__ import annotations

import math
import threading
import time
from types import SimpleNamespace


class FakeRejected(Exception):
    def __init__(self, cmd, code, message="fake reject"):
        super().__init__(message)
        self.cmd = cmd
        self.code = code


class _Msg:
    def __init__(self, value, hz=100.0, timestamp=0.0):
        self.value = value
        self.hz = hz
        self.timestamp = timestamp


class _Joint:
    def __init__(self):
        self.q = 0.0
        self.dq = 0.0
        self.tau = 0.0
        self.t_mos = 30.0
        self.t_coil = 32.0
        self.err = 0


class _State:
    def __init__(self, n=7):
        self.seq = 0
        self.mode = 0
        self.mode_name = "INIT"
        self.flags = 0
        self.joints = [_Joint() for _ in range(n)]
        self.joint_fault = 0
        self.enabled = False


class _Params:
    def __init__(self, arm):
        self._arm = arm
        self.q_min = {0: -2.827, 1: -1.745, 2: -2.827, 3: -3.0715,
                      4: -2.827, 5: -1.570, 6: -1.570}
        self.q_max = {0: 2.827, 1: 1.745, 2: 2.827, 3: 0.0175,
                      4: 2.827, 5: 1.570, 6: 1.570}
        self.pmax = {0: 12.566, 1: 12.566, 2: 12.5, 3: 12.5,
                     4: 12.5, 5: 12.5, 6: 12.5}
        self.set_calls = []
        self.get_calls = []
        self.allow_widen = True

    def get_joint_param(self, idx, timeout=1.0):
        idx = int(idx)
        self.get_calls.append(idx)
        return _Msg(SimpleNamespace(
            idx=idx, kp=0.0, kd=0.0, tau_max=1.0,
            q_min=self.q_min[idx], q_max=self.q_max[idx]))

    def set_joint_limits(self, idx, q_min, q_max):
        idx = int(idx)
        self.set_calls.append((idx, float(q_min), float(q_max)))
        if self._arm.enabled:
            q = self._arm._state.joints[idx].q
            if q < q_min or q > q_max:
                raise FakeRejected(0x23, 0x03, "armed target outside")
        if not self.allow_widen:
            # 模拟旧固件：回 ACK 但值不变（只允许收窄）
            q_min = max(q_min, self.q_min[idx])
            q_max = min(q_max, self.q_max[idx])
        pmax = self.pmax[idx]
        nmin = max(-pmax, min(pmax, float(q_min)))
        nmax = max(-pmax, min(pmax, float(q_max)))
        if not (nmin < nmax):
            raise FakeRejected(0x23, 0x02, "empty range")
        q = self._arm._state.joints[idx].q
        if q < nmin or q > nmax:
            raise FakeRejected(0x23, 0x02, "current q outside")
        self.q_min[idx] = nmin
        self.q_max[idx] = nmax


class FakeArm:
    instances = []
    # 硬限位（带 0.1 rad 偏移，模拟真实挡块与 URDF 名义值的差异）
    HARD_OFFSET = 0.1
    STOPS = {
        0: (-2.827433, 2.827433), 1: (-1.745329, 1.745329),
        2: (-2.827433, 2.827433), 3: (-3.089233, 0.034907),
        4: (-2.827433, 2.827433), 5: (-1.570796, 1.570796),
        6: (-1.570796, 1.570796),
    }
    WIDE = {0: 12.566, 1: 12.566, 2: 12.5, 3: 12.5, 4: 12.5, 5: 12.5, 6: 12.5}

    def __init__(self, port=None, min_firmware=(1, 5, 0), **kwargs):
        self.port = port
        self.min_firmware = min_firmware
        self.firmware = "Litearm1.14.3-7J"
        self.fw_version = (1, 14, 3)
        self.n = 7
        self._state = _State(7)
        self.params = _Params(self)
        self.enabled = False
        self.closed = False
        self.events = []
        self.mit_cmds = []
        self.motor_zero_calls = []
        self.enable_calls = 0
        self.disable_calls = 0
        self.reset_calls = 0
        self.clear_calls = 0
        self.save_params_calls = 0
        self._t0 = time.monotonic()
        self._lock = threading.Lock()
        FakeArm.instances.append(self)

    # --- 生命周期 ---
    def connect(self, port=None):
        self.events.append(("connect", self.port))
        return self

    def close(self):
        self.closed = True
        self.events.append(("close",))

    # --- 状态 ---
    def _refresh_seq(self):
        self._state.seq = int((time.monotonic() - self._t0) * 1000) + 1

    def get_state(self, refresh=False, timeout=0.5):
        self._refresh_seq()
        return _Msg(self._state)

    # --- 使能/失能 ---
    def enable(self, attempts=12):
        self.enable_calls += 1
        self.events.append(("enable",))
        self.enabled = True
        self._state.enabled = True
        self._state.mode_name = "INIT"
        for j in self._state.joints:
            j.err = 1
        return None

    def disable(self):
        self.disable_calls += 1
        self.events.append(("disable",))
        self.enabled = False
        self._state.enabled = False
        self._state.mode_name = "INIT"
        for j in self._state.joints:
            j.err = 0
        return None

    def reset(self):
        self.reset_calls += 1
        self.events.append(("reset",))
        self.enabled = False
        self._state.enabled = False
        self._state.mode_name = "INIT"
        self._state.joint_fault = 0
        for j in self._state.joints:
            j.err = 0
        return None

    def clear_faults(self):
        self.clear_calls += 1
        self.events.append(("clear_faults",))
        self._state.joint_fault = 0
        if self.enabled:
            for j in self._state.joints:
                j.err = 1
        return None

    def emergency_stop(self):
        self.events.append(("estop",))
        self.reset()

    # --- MIT_ALL 透传（简化动力学，用于 seek/drive 闭环测试）---
    def send_mit_all(self, q, dq, kp, kd, tau):
        with self._lock:
            if not self.enabled:
                raise FakeRejected(0x05, 0x03, "not enabled")
            q = [float(x) for x in q]
            kp = [float(x) for x in kp]
            kd = [float(x) for x in kd]
            tau = [float(x) for x in tau]
            self.mit_cmds.append((list(q), list(dq), kp, kd, tau))
            for i in range(7):
                j = self._state.joints[i]
                # 固件把目标 q 钳到当前软限位
                target = max(self.params.q_min[i], min(self.params.q_max[i], q[i]))
                if kp[i] > 0.0:
                    # 一帧向目标走 60%，足够闭环收敛
                    j.q += (target - j.q) * 0.6
                if abs(tau[i]) > 1e-9:
                    j.q += math.copysign(0.03, tau[i])
                lo, hi = self.STOPS[i]
                lo += self.HARD_OFFSET
                hi += self.HARD_OFFSET
                if j.q < lo:
                    j.q = lo
                if j.q > hi:
                    j.q = hi
                j.dq = 0.0
            return None

    # --- CMD_MOTOR_ZERO 0x0C ---
    def motor_zero(self, axes=None, timeout=5.0):
        if self.enabled:
            raise FakeRejected(0x0C, 0x04, "must disable first")
        if axes is None:
            axes = list(range(7))
        axes = [int(a) for a in axes]
        if not axes:
            raise FakeRejected(0x0C, 0x02, "empty mask")
        for idx in axes:
            if not (self.params.q_min[idx] <= 0.0 <= self.params.q_max[idx]):
                raise FakeRejected(0x0C, 0x06, "zero not in limits")
        self.motor_zero_calls.append(list(axes))
        self.events.append(("motor_zero", tuple(axes)))
        for idx in axes:
            self._state.joints[idx].q = 0.0
        # 固件 Z_COMMIT 调 ctrl_reset
        self.reset()
        self._refresh_seq()
        return None

    def save_params(self):
        self.save_params_calls += 1
        raise AssertionError("工具不应调用 save_params()/0x25")


def make_fake_module():
    import types
    mod = types.ModuleType("litearm")
    mod.Arm = FakeArm
    errors = types.ModuleType("litearm.errors")

    def describe_exc(exc):
        return SimpleNamespace(text=f"{exc.__class__.__name__}: {exc}")

    errors.describe_exc = describe_exc
    mod.errors = errors
    return mod, errors
