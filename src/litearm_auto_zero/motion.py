"""Seek, drive, write-zero and the single-axis calibration flow."""

from __future__ import annotations

import math
import time

from .bus import _ui_input, tick
from .constants import (
    HOLD_GAIN,
    I_MAX,
    KI,
    MOVE_EPS,
    PER_AXIS_GAIN,
    SEEK_LEAD,
    SEEK_TIMEOUT,
    SIDES,
    STALL_TIME,
    STOPS,
    VERIFY_TOL,
)
from .errors import ZeroingCancelled
from .link import _fmt_exc
from .types import ZeroingOptions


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
        bus.check_stop()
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
                bus.log(f"J{axis} 已触限，稳定 {settle_s:g}s 后记录角度 …")
                t_end = time.monotonic() + settle_s
                samples = []
                t_settle = time.monotonic()
                while time.monotonic() < t_end:
                    bus.check_stop()
                    bus.poll(0.0)
                    bus.check_fresh()
                    q = bus.q[axis]
                    bus.send_hold(target_esc=axis, q_target=target,
                                  kp=kp, kd=kd,
                                  tau=side * (tau_base + integ))
                    samples.append(q)
                    t_settle = tick(bus, t_settle)
                if samples:
                    n = max(1, int(bus.hz * 0.2))
                    tail = samples[-n:]
                    return sum(tail) / len(tail)
            return q
        if time.monotonic() - t0 > SEEK_TIMEOUT:
            raise TimeoutError(
                f"J{axis} 朝 {side:+d} 巡视超时（走了 "
                f"{abs(q - q_start):.3f} rad）—— 没走到硬限位")
        t_next = tick(bus, t_next)


def drive_to(bus, axis, q_des, rate, timeout=60.0):
    """限速把目标轴开到 q_des（其余轴按实测位保持）。返回最终 q。"""
    qt = bus.q[axis]
    kd = HOLD_GAIN[axis][1]
    t0 = time.monotonic()
    t_prev = time.monotonic()
    t_next = time.monotonic()
    stable = 0
    while time.monotonic() - t0 < timeout:
        bus.check_stop()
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
        t_next = tick(bus, t_next)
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
            bus.log(f"J{esc} 写零前固件失能失败：{_fmt_exc(exc)}", "ERROR")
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
        bus.log(f"J{esc} 固件 0x0C 标零失败：{_fmt_exc(exc)}", "ERROR")
        bus.controlling = False
        return False, False
    ack = True
    # 固件 Z_COMMIT 已 ctrl_reset()；等复位后的状态帧恢复
    st0 = bus._fw_state
    seq0 = getattr(st0, "seq", None) if st0 is not None else None
    alive = False
    deadline = time.monotonic() + max(1.0, float(timeout))
    while time.monotonic() < deadline:
        bus.check_stop()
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
def run_axis(bus, axis, options=None):
    """单轴：撞挡 → 回 q_zero →（只失能该轴）0xFE+0xAA → 重新使能持位。

    整臂由宿主一次性使能并锁定 hold_targets；本函数只让目标轴运动，
    写零时也只失能该轴，其余 6 轴全程收保持帧、使能持位不动。
    出错时异常继续上抛，整臂保持现状，由宿主决定是否失能。
    """
    options = ZeroingOptions.from_namespace(options)
    lo, hi = STOPS[axis]
    sides = SIDES[axis]
    kp, tau = PER_AXIS_GAIN[axis]
    kd = HOLD_GAIN[axis][1]
    if options.seek_kp is not None:
        kp = float(options.seek_kp)
    if options.tau_seek is not None:
        tau = float(options.tau_seek)

    bus.last_axis_event = None
    bus.log(f"===== J{axis}：挡块 [{lo:+.4f}, {hi:+.4f}]，方向 {sides}，"
            f"kp={kp:g} kd={kd:g} tau={tau:g} =====")

    not_enabled = [i for i in bus.ids if bus.err.get(i) != 0x1]
    if not_enabled:
        bus.log(f"轴 {', '.join(f'J{i}' for i in not_enabled)} 未处于使能保持，"
                f"整臂必须全部使能持位才能继续。", "ERROR")
        bus.emit("axis_done", axis=axis, code="not_enabled", severity="error",
                 detail="arm is not enabled")
        return 2

    try:
        q_stops = {}
        for side in sides:
            tag = "+" if side > 0 else "−"
            bus.log(f"J{axis} 朝 {tag} 挡块推进 …")
            bus.emit("phase", phase="seek", axis=axis, side=side)
            t0 = time.monotonic()
            q_stop = seek(bus, axis, side, kp, kd, tau, options.v_seek,
                          settle_s=options.settle_s)
            q_stops[side] = q_stop
            bus.log(f"  撞到 {tag} 挡 q_stop={q_stop:+.4f}"
                    f"（{time.monotonic() - t0:.1f}s）", "OK")
            bus.emit("stop_found", phase="seek", axis=axis, side=side, q=q_stop)

        if len(q_stops) == 2:
            e = {s: q - (hi if s > 0 else lo) for s, q in q_stops.items()}
            for s, v in e.items():
                bus.log(f"  e{' +' if s > 0 else '−'} = {v:+.4f} rad "
                        f"({math.degrees(v):+.2f}°)")
            diff = abs(e[+1] - e[-1])
            bus.log(f"  双侧一致性 |e+ − e−| = {diff:.4f} rad "
                    f"({math.degrees(diff):.2f}°)"
                    + ("  ⚠ 超过 0.5°" if diff > 0.0087 else ""),
                    "WARN" if diff > 0.0087 else "INFO")
            covered = (q_stops[+1] - q_stops[-1]) / (hi - lo)
            # 覆盖率仅作参考：实际机械行程与 URDF 名义挡块角不一定一致，
            # 不再据此判失败（2026-12-05 用户要求去掉该不可信判断）。
            bus.log(f"  行程覆盖 URDF {covered * 100:.0f}%（仅供参考）")
            q_zero = (e[+1] + e[-1]) / 2.0
        else:
            # 单侧参考（J4）：撞到该侧硬限位后往回退 backoff，退到的位置即 q=0。
            s = next(iter(q_stops))
            backoff = math.radians(options.backoff_deg)
            q_zero = q_stops[s] - s * backoff
            urdf_side = hi if s > 0 else lo
            warn = ""
            if abs(backoff) < abs(urdf_side) - 1e-9:
                warn = (f"  ⚠ 退让角 {options.backoff_deg:g}° < URDF 该侧限位 "
                        f"{abs(math.degrees(urdf_side)):.2f}°")
            bus.log(f"  单侧参考（{'+' if s > 0 else '−'} 挡）："
                    f"q_stop={q_stops[s]:+.4f}，往里退 {options.backoff_deg:g}° → "
                    f"q_zero={q_zero:+.4f}" + warn, "WARN" if warn else "INFO")
        bus.log(f"  q_zero = {q_zero:+.4f} rad（当前电机坐标系）", "OK")
        bus.emit("q_zero", phase="return", axis=axis, q=q_zero)

        bus.log(f"J{axis} 开到 q_zero={q_zero:+.4f} …")
        bus.emit("phase", phase="return", axis=axis)
        q_at = drive_to(bus, axis, q_zero, options.v_seek)
        bus.log(f"  已到位 q={q_at:+.4f}", "OK")

        if options.seek_only:
            bus.log(f"--seek-only：不写电机零点；J{axis} 停在 q_zero 由电机持位。")
            bus.emit("axis_done", axis=axis, code="seek_only", q=q_at)
            return 0

        # 只失能当前轴：0xFE 覆盖零点 + 0xAA 写 Flash，不可逆。
        # 其余 6 轴由 set_zero_and_save 持续发 MIT 保持帧，使能持位不动。
        # 用户要求：回到 q_zero 后直接写入，不再人工判断/确认，只打印提醒。
        bus.log(f"J{axis} 已到 q_zero，立即只失能该轴写零（其余 6 轴保持使能持位）"
                f"—— 该轴重力下垂请托住。", "WARN")

        bus.disable_axis(axis)
        bus.emit("phase", phase="write", axis=axis)
        bus.log(f"J{axis} 已失能（其余 6 轴保持使能持位）—— 执行达妙 0xFE 设零 + "
                f"0xAA 保存 Flash（约 2~2.5s）…", "WARN")
        t0 = time.monotonic()
        alive, ack = set_zero_and_save(bus, axis, timeout=8.0)
        if not alive:
            bus.log("0xFE/0xAA 后 8 秒内无应答。0xAA 应答常被电机自复位吞掉，"
                    "不代表一定失败；但无法确认恢复，停止后续轴以防不一致。"
                    "其余轴仍在使能持位；请断电重启后复核该轴零点，再重跑。", "ERROR")
            bus.emit("axis_done", axis=axis, code="write_unconfirmed",
                     severity="error")
            return 2
        bus.log(f"0xFE/0xAA 已发出（{time.monotonic() - t0:.1f}s，"
                f"{'收到 0xAA 应答' if ack else '0xAA 应答被自复位吞掉，按恢复应答确认'}）",
                "OK")

        # 写零后该轴处于失能/自复位：用新零点（q≈0）作保持目标并重新使能
        # 零点已写入：目标是新零点 0，不是自复位期间下垂后的实测 q
        bus.hold_targets[axis] = 0.0
        bus.emit("phase", phase="verify", axis=axis)
        if not bus.enable_axis(axis):
            bus.log(f"J{axis} 写零后重新使能失败（其余 6 轴仍在保持）。", "ERROR")
            bus.emit("axis_done", axis=axis, code="reenable_failed",
                     severity="error")
            return 2
        bus.hold_except(None, seconds=0.3)
        q_after = bus.q.get(axis)
        ok = q_after is not None and abs(q_after) <= VERIFY_TOL
        shown = float("nan") if q_after is None else q_after
        bus.log(f"0xFE 后 J{axis} q = {shown:+.4f}（应 ≈0）", "OK" if ok else "WARN")
        bus.emit("axis_done", axis=axis, q=q_after,
                 code="ok" if ok else "verify_failed",
                 severity="info" if ok else "warning")
        return 0 if ok else 1
    except ZeroingCancelled:
        bus.log("已停止，整臂仍在保持。", "WARN")
        bus.emit("phase", phase="cancelled", axis=axis, code="cancelled",
                 severity="warning")
        raise
    except Exception as exc:                    # noqa: BLE001
        bus.log("流程异常，整臂仍在保持；确认安全后失能。", "WARN")
        bus.log(f"{exc.__class__.__name__}: {exc}", "ERROR")
        bus.emit("axis_done", axis=axis, code="error", severity="error",
                 detail=str(exc))
        raise


# ══════════════════════════════════════════════════════════════════════════
# 宿主确认与手动调零
# ══════════════════════════════════════════════════════════════════════════
def confirm_disable(bus, prompt, *, yes=False):
    """等待人工确认失能；宿主 ui 提供 finish_hold 时由它驱动界面。"""
    if bus.stop_event is not None:
        bus.stop_event.clear()
    ui = getattr(bus, "ui", None)
    if yes:
        return
    if ui is not None and hasattr(ui, "finish_hold"):
        ui.finish_hold(bus, prompt)
        return
    try:
        _ui_input(bus, prompt)
    except EOFError:
        pass


def disable_with_prompt(bus, *, axis=0, yes=False):
    who = f"J{axis}" if axis else "机械臂"
    confirm_disable(
        bus, f"{who} 仍使能保持中。失能前请托住，确认后失能：", yes=yes)
    bus.disable_all()
    bus.log("已失能。", "WARN")


def finish_hold(bus, *, yes=False):
    """流程正常结束：整臂仍使能持位，提示托住后失能。"""
    if bus is None or not bus.controlling:
        return
    confirm_disable(
        bus,
        "流程结束。整臂仍在使能持位；退出前请托住/支撑机械臂，确认后失能：",
        yes=yes)
    bus.disable_all()
    bus.log("已失能整臂。", "WARN")


def manual_zero_axis(bus, axis, options=None):
    """单轴人工调零：只失能该轴 → 人手推到目标位置 → 0xFE+0xAA → 回零保持。

    运行前提：整臂处于使能持位。全程只失能 axis，其余 6 轴持续收 MIT
    保持帧、使能持位不动。J4 可推至末端水平，其他轴按需要推到位。
    宿主需在 bus.ui 上提供 wait_enter_holding(bus, axis, prompt)，返回
    ``"write"`` / ``"cancel"`` / ``"eof"``（``True`` 仍按写入处理）。此流程
    写完 3 秒后自动失能整臂；非阻塞宿主应改用 ``ZeroingSession.manual_*``。
    """
    options = ZeroingOptions.from_namespace(options)
    bus.log(f"===== J{axis} 单轴手动调零（整臂保持，仅 J{axis} 失能）=====")

    bad = [i for i in bus.ids if i != axis and bus.err.get(i) != 0x1]
    if bad:
        bus.log(f"其余轴未处于使能保持：{', '.join(f'J{i}' for i in bad)}，"
                f"取消 J{axis} 手动调零。", "ERROR")
        return 2

    bus.hold_except(axis, seconds=0.2)

    # 直接失能该轴，不再弹「即将失能」确认（2026-12-05 用户要求）。
    bus.disable_axis(axis)
    bus.log(f"J{axis} 已失能（仅 J{axis}；其余 6 轴保持使能持位）。", "WARN")
    bus.emit("manual_released", phase="manual", axis=axis)

    ui = getattr(bus, "ui", None)
    if ui is None or not hasattr(ui, "wait_enter_holding"):
        bus.log(f"没有可用的交互界面，无法等待人工推动 J{axis}；"
                f"J{axis} 保持失能，其余轴保持。", "ERROR")
        return 2
    answered = ui.wait_enter_holding(
        bus, axis,
        f"请用手推动 J{axis} 关节到目标位置（J4 可推至末端水平/所需零位），"
        f"到位后按 Enter 写入零点（0xFE+0xAA）。写入后立即回零，"
        f"3 秒后自动失能整臂，请确认安全：")
    if not (answered is True or answered == "write"):
        if answered == "eof":
            bus.log(f"stdin 已关闭，无法等待人工推动 J{axis}；J{axis} 保持失能，"
                    f"其余轴保持。", "ERROR")
        else:
            bus.log(f"已取消 J{axis} 手动调零，未写零点；J{axis} 保持失能，"
                    f"其余轴保持。", "WARN")
        return 2

    t0 = time.monotonic()
    alive, ack = set_zero_and_save(bus, axis, timeout=8.0)
    if not alive:
        bus.log(f"J{axis} 0xFE/0xAA 后 8 秒内无应答；J{axis} 保持失能，"
                f"其余轴仍在保持。", "ERROR")
        return 2
    bus.log(f"J{axis} 0xFE/0xAA 已发出（{time.monotonic() - t0:.1f}s，"
            f"{'收到 0xAA 应答' if ack else '0xAA 应答被自复位吞掉，按恢复应答确认'}）",
            "OK")

    # 回零保持：以新零点（q≈0）为保持目标重新使能该轴
    # 零点已写入：目标是新零点 0，不是自复位期间下垂后的实测 q
    bus.hold_targets[axis] = 0.0
    if not bus.enable_axis(axis):
        bus.log(f"J{axis} 设零后重新使能失败（其余轴仍在保持）。", "ERROR")
        return 2
    bus.hold_except(None, seconds=0.3)
    q_after = bus.q.get(axis)
    ok = q_after is not None and abs(q_after) <= VERIFY_TOL
    shown = float("nan") if q_after is None else q_after
    bus.log(f"J{axis} 已设零并回零保持：q = {shown:+.4f}（应 ≈0）",
            "OK" if ok else "WARN")
    bus.emit("manual_written", phase="manual", axis=axis, q=q_after,
             code="ok" if ok else "verify_failed")

    # 用户要求：写完零点回零后 3 秒自动失能整臂，不再等人工确认
    bus.log(f"J{axis} 手动调零完成；3 秒后自动失能整臂，请确认安全。", "WARN")
    bus.hold_except(None, seconds=3.0)
    bus.disable_all()
    bus.log("已自动失能整臂。", "WARN")
    return 0 if ok else 1
