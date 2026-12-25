"""Command-line entry point for litearm-auto-zero."""

from __future__ import annotations

import argparse
import os
import select
import sys
import time

from .bus import (
    ArmBus,
    auto_clear_before_safety,
    handle_enabled_axes,
    tick,
)
from .console import (
    banner,
    error,
    log,
    print_states,
    result,
    step,
)
from .constants import (
    CAN_BITRATE,
    DEFAULT_MODELS,
    HOLD_GAIN,
    MODEL_LIMITS,
    SERIAL_BAUD,
)
from .errors import ZeroingCancelled
from .link import FirmwareLink, list_ports, probe_slcan, read_states
from .motion import (
    disable_with_prompt,
    finish_hold,
    manual_zero_axis,
    run_axis,
)
from .types import parse_axes


class ConsoleUi:
    """stdin/stdout host adapter for the standalone CLI."""

    def input(self, prompt=""):
        return input(prompt)

    def wait_enter_holding(self, bus, exclude, prompt):
        print(prompt, flush=True)

        def _keep_and_show(exclude, next_show):
            now = time.monotonic()
            bus.poll(0)
            bus.check_fresh(exclude=exclude)
            for esc in bus.ids:
                if esc == exclude:
                    continue
                hkp, hkd = HOLD_GAIN[esc]
                bus.send_mit(esc, bus.hold_targets[esc], 0.0, hkp, hkd, 0.0)
            if now >= next_show:
                q = bus.q.get(exclude)
                err = bus.err.get(exclude)
                if q is not None and err is not None:
                    print(f"\rJ{exclude} 当前角：q={q:+.4f} rad "
                          f"({q * 57.29578:+.1f}°)，err=0x{err:X}   ",
                          end="", flush=True)
                next_show = now + 0.5
            return next_show

        if os.name == "nt":
            import msvcrt
            t_next = time.monotonic()
            next_show = 0.0
            while True:
                bus.check_stop()
                next_show = _keep_and_show(exclude, next_show)
                if msvcrt.kbhit():
                    if msvcrt.getwch() in ("\r", "\n"):
                        print(flush=True)
                        return True
                t_next = tick(bus, t_next)

        fd = sys.stdin.fileno()
        t_next = time.monotonic()
        next_show = 0.0
        while True:
            bus.check_stop()
            next_show = _keep_and_show(exclude, next_show)
            r, _w, _x = select.select([fd], [], [], 0)
            if r:
                data = os.read(fd, 4096)
                print(flush=True)
                if not data:                    # EOF：绝不当作「已确认」
                    return False
                if b"\n" in data or b"\r" in data:
                    return True
            t_next = tick(bus, t_next)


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
            ans = input(
                "可直接输入串口路径（如 /dev/ttyACM0，回车退出）：").strip()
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
    ans = input("输入编号（默认 1）：").strip() or "1"
    try:
        return hits[int(ans) - 1]
    except (ValueError, IndexError):
        log(f"非法选择：{ans}", "ERROR")
        return None


def _parse_axes(args):
    try:
        return parse_axes(axis=args.axis, axes=args.axes)
    except ValueError as exc:
        raise SystemExit(str(exc))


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
        description="STM32 固件自动贴挡标零：MIT 撞挡 + 固件 0x0C 写零点")
    ap.add_argument("--port", default="", help="固件串口（如 /dev/ttyACM0、COM5）；缺省交互选择")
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
                    help="兼容旧参数，固件链路已不使用")
    ap.add_argument("--bitrate", default=CAN_BITRATE,
                    choices=["S0", "S1", "S2", "S3", "S4", "S5", "S6", "S7", "S8"],
                    help="兼容旧参数，固件链路已不使用")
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
            print(f"{dev}  {('CDC ' + ver) if ver else '非 STM32 CDC 设备'}",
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

    banner("STM32 固件自动贴挡标零", {
        "轴顺序": " → ".join(f"J{a}" for a in axes),
        "模式": ("只读状态" if args.status else
                 f"J{args.manual_zero} 单轴手动调零" if args.manual_zero else
                 "只寻位（不写零点）" if args.seek_only else "写电机 Flash 零点"),
        "控制帧率": f"{args.hz:g}Hz",
        "型号": ", ".join(f"J{i}:{models[i]}" for i in axes),
    })
    log("前提：机械臂已由支架/工装支撑（脚本会整臂使能并锁位）；"
        "STM32 固件/其它上位机不得同时控制电机。", "WARN")
    log("整臂一次性使能并锁定当前位姿：标定中只有当前轴运动，其余轴保持"
        "使能持位；写零点时也只失能当前轴。", "INFO")
    log("建议先给机械臂断电重启再运行：0xAA 会把电机 RAM 里的运行参数一并固化。",
        "WARN")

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
        link = FirmwareLink(port, log=log)
        link.open()
        log(f"已打开 {port}（固件 {link.version or '未识别'}）", "OK")

        all_ids = [1, 2, 3, 4, 5, 6, 7]
        bus = ArmBus(link, all_ids, dict(DEFAULT_MODELS), args.hz,
                     ui=ConsoleUi(), log=log)
        bus.models.update(models)

        # 1. 读初始状态
        states = read_states(link, all_ids, bus.models, args.timeout, retries=4)
        missing = [i for i in all_ids if i not in states]
        print_states(states, all_ids, bus.models)
        if missing:
            log(f"读不到反馈的轴：{', '.join('J%d' % i for i in missing)}。"
                f"请检查：USB 线缆、电机供电、急停以及该轴接线。", "ERROR")
            return 2
        log("全部轴状态读取完成。", "OK")
        if any(states[i]["err"] == 0xD for i in all_ids):
            log("部分轴 err=0xD（通讯超时锁存）：失能空闲时的常见状态码。",
                "INFO")

        if args.status:
            log("--status：只读模式，未写入任何零点。")
            return 0

        # 整臂一次性使能并锁定当前位姿：之后只有正在标的那根轴会动。
        bus.adopt_states(states)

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
            bus.adopt_states(states)
            print_states(states, all_ids, bus.models)

        # 安全前置检查覆盖全部 7 轴（整臂一旦使能就全部持位）。
        bad = auto_clear_before_safety(bus, states, all_ids)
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
            disable_with_prompt(bus, yes=args.yes)
            return 2
        log("整臂已使能并锁定当前位姿持位；标定过程中只有当前轴会动。", "OK")

        # 单轴人工调零模式：不跑自动标定，只处理指定关节
        if args.manual_zero:
            axis = int(args.manual_zero)
            rc = manual_zero_axis(bus, axis, args)
            finish_hold(bus, yes=args.yes)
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
        finish_hold(bus, yes=args.yes)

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
    except (KeyboardInterrupt, ZeroingCancelled):
        log("已中断。", "WARN")
        if bus is not None and bus.controlling:
            disable_with_prompt(bus, yes=args.yes)
        return 130
    except Exception as exc:                    # noqa: BLE001
        if bus is not None and bus.controlling:
            log("流程异常，整臂仍在保持；确认安全后失能。", "WARN")
            try:
                disable_with_prompt(bus, yes=args.yes)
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
