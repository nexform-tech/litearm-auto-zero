"""Value types shared by the zeroing engine and its hosts."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

from .constants import DEFAULT_AXES


@dataclass(frozen=True)
class ZeroingOptions:
    """Tunables for a zeroing run. Defaults match the production tool."""

    v_seek: float = 0.3
    settle_s: float = 1.0
    seek_only: bool = False
    seek_kp: float | None = None
    tau_seek: float | None = None
    backoff_deg: float = 5.0
    hz: float = 50.0
    timeout: float = 0.4

    @classmethod
    def from_namespace(cls, args: Any) -> "ZeroingOptions":
        """Build options from an argparse Namespace or any attribute holder."""
        if args is None:
            return cls()
        if isinstance(args, cls):
            return args
        return cls(
            v_seek=float(getattr(args, "v_seek", cls.v_seek)),
            settle_s=float(getattr(args, "settle_s", cls.settle_s)),
            seek_only=bool(getattr(args, "seek_only", cls.seek_only)),
            seek_kp=getattr(args, "seek_kp", None),
            tau_seek=getattr(args, "tau_seek", None),
            backoff_deg=float(getattr(args, "backoff_deg", cls.backoff_deg)),
            hz=float(getattr(args, "hz", cls.hz)),
            timeout=float(getattr(args, "timeout", cls.timeout)),
        )


@dataclass(frozen=True)
class ZeroingEvent:
    """Structured progress/result event for hosts that render their own UI."""

    kind: str
    phase: str | None = None
    axis: int | None = None
    side: int | None = None
    index: int | None = None
    total: int | None = None
    q: float | None = None
    code: str | None = None
    severity: str = "info"
    detail: str | None = None


@dataclass(frozen=True)
class AxisResult:
    """Outcome of one joint's zeroing step."""

    axis: int
    status: str                 # written | seek_only | verify_failed | failed
    q_after: float | None = None
    code: str | None = None
    detail: str | None = None


def parse_axes(axis: int | None = None,
               axes: list[int] | tuple[int, ...] | str | None = None) -> list[int]:
    """Normalize CLI-style axis selectors into a validated list.

    Only ``None`` (and the CLI's empty string) selects the default J7→J1 order.
    An explicit empty sequence is rejected instead of silently meaning "all".
    """
    has_axis = axis is not None and axis != ""
    has_axes = axes is not None and axes != ""
    if has_axis and has_axes:
        raise ValueError("axis and axes are mutually exclusive")
    try:
        if has_axis:
            out = [int(axis)]
        elif not has_axes:
            out = list(DEFAULT_AXES)
        elif isinstance(axes, str):
            out = [int(x) for x in axes.replace("，", ",").split(",") if x.strip()]
        else:
            out = [int(x) for x in axes]
    except (TypeError, ValueError):
        raise ValueError(f"invalid joint number: {axes if has_axes else axis!r}") from None
    if not out:
        raise ValueError("joint list is empty")
    bad = [a for a in out if a not in range(1, 8)]
    if bad:
        raise ValueError(f"invalid joint number: {out}")
    return out
