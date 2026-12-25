"""Automatic hard-stop zeroing for LiteArm robotic arms.

The library owns the calibration engine and runs on an ``litearm.Arm`` supplied
by the host. See ``ZeroingSession`` for the high-level API.
"""

from __future__ import annotations

from .bus import (
    ArmBus,
    auto_clear_before_safety,
    clear_faults,
    handle_enabled_axes,
    safety_check,
    tick,
)
from .console import log, print_states
from .constants import (
    ALL_IDS,
    DEFAULT_AXES,
    DEFAULT_MODELS,
    ERR_FW_FAULT,
    ERR_TEXT,
    FEEDBACK_TIMEOUT,
    FW_MIN_VERSION,
    HOLD_GAIN,
    JOG_DEADMAN,
    JOG_LEAD,
    JOG_STOP_DELAY,
    MODEL_LIMITS,
    PER_AXIS_GAIN,
    SIDES,
    STOPS,
    VERIFY_TOL,
)
from .errors import (
    ArmEnabledError,
    FirmwareTooOldError,
    PreflightError,
    ZeroingCancelled,
    ZeroingError,
)
from .link import FirmwareLink, firmware_version, list_ports, probe_slcan, read_states
from .motion import (
    disable_with_prompt,
    finish_hold,
    manual_zero_axis,
    run_axis,
    set_zero_and_save,
)
from .session import ZeroingSession
from .types import AxisResult, ZeroingEvent, ZeroingOptions, parse_axes

__version__ = "0.1.2"

__all__ = [
    "__version__",
    "ALL_IDS",
    "DEFAULT_AXES",
    "DEFAULT_MODELS",
    "ERR_FW_FAULT",
    "ERR_TEXT",
    "FEEDBACK_TIMEOUT",
    "FW_MIN_VERSION",
    "HOLD_GAIN",
    "JOG_DEADMAN",
    "JOG_LEAD",
    "JOG_STOP_DELAY",
    "MODEL_LIMITS",
    "PER_AXIS_GAIN",
    "SIDES",
    "STOPS",
    "VERIFY_TOL",
    "ArmBus",
    "AxisResult",
    "ArmEnabledError",
    "FirmwareLink",
    "FirmwareTooOldError",
    "PreflightError",
    "ZeroingCancelled",
    "ZeroingError",
    "ZeroingEvent",
    "ZeroingOptions",
    "ZeroingSession",
    "auto_clear_before_safety",
    "clear_faults",
    "disable_with_prompt",
    "firmware_version",
    "finish_hold",
    "handle_enabled_axes",
    "list_ports",
    "log",
    "manual_zero_axis",
    "parse_axes",
    "print_states",
    "probe_slcan",
    "read_states",
    "run_axis",
    "safety_check",
    "set_zero_and_save",
    "tick",
]
