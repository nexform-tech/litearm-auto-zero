#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CLI entry point. The calibration engine lives in ``litearm_auto_zero``."""

from __future__ import annotations

import os
import sys

_SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "src")
if os.path.isdir(_SRC) and _SRC not in sys.path:
    sys.path.insert(0, _SRC)

from litearm_auto_zero.cli import main  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(main())
