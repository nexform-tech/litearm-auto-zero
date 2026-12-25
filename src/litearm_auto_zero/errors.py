"""Public exceptions raised by the zeroing library."""

from __future__ import annotations


class ZeroingError(RuntimeError):
    """A zeroing operation could not proceed or did not finish safely."""

    def __init__(self, code: str, detail: str = "", *, axis: int | None = None):
        self.code = str(code)
        self.detail = str(detail)
        self.axis = axis
        msg = f"{self.code}: {self.detail}" if self.detail else self.code
        super().__init__(msg)


class ZeroingCancelled(Exception):
    """The caller's stop event was set; the arm was left in its current state."""


class FirmwareTooOldError(ZeroingError):
    """The connected arm's firmware predates FW_MIN_VERSION."""

    def __init__(self, current: str, required: tuple[int, int, int]):
        self.current = str(current or "")
        self.required = tuple(required)
        need = ".".join(str(x) for x in self.required)
        super().__init__(
            "firmware_too_old",
            f"firmware {self.current or 'unknown'} < {need}",
        )


class ArmEnabledError(ZeroingError):
    """The arm is enabled and the caller did not allow disabling it first."""

    def __init__(self, axes):
        self.axes = list(axes)
        names = ", ".join(f"J{i}" for i in self.axes)
        super().__init__(
            "arm_enabled",
            f"arm is enabled ({names}); disable it first or pass disable_if_enabled=True",
        )


class PreflightError(ZeroingError):
    """Safety checks refused to start zeroing."""

    def __init__(self, problems):
        self.problems = list(problems)
        parts = []
        for problem in self.problems:
            if isinstance(problem, tuple) and len(problem) == 2:
                parts.append(f"J{problem[0]}: {problem[1]}")
            else:
                parts.append(str(problem))
        super().__init__("preflight_failed", "; ".join(parts))
