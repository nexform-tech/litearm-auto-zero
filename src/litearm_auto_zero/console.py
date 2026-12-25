"""Console formatting helpers used by the standalone CLI and GUI."""

from __future__ import annotations

import math
import os
import sys

from .constants import STOPS

# ---------------------------------------------------------------- 输出
# 与产线上位机测试项脚本同一套：banner → step → 步骤汇总 → 测试结果。
_LEVELS = {"INFO": "[INFO]", "OK": "[ OK ]", "WARN": "[WARN]", "ERROR": "[ERR ]"}
_ALIAS = {"info": "INFO", "ok": "OK", "warn": "WARN", "warning": "WARN",
          "error": "ERROR", "err": "ERROR", "fatal": "ERROR"}
_COLOR = {"INFO": "\033[36m", "OK": "\033[32m", "WARN": "\033[33m", "ERROR": "\033[31m"}
_RESET = "\033[0m"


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
