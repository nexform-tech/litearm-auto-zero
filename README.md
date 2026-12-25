English | [简体中文](README.zh-CN.md)

litearm-auto-zero is the zeroing engine and tool for the LITEARM arm. Production-line
operators run it after mounting the arm on its bracket to calibrate every joint
zero, and test engineers use it to re-zero a single joint or jog the arm during
checkout. The GUI is the default interface; the CLI and the `litearm_auto_zero`
Python library share the same engine.

# litearm-auto-zero

## 1. Run the GUI (default)

Download the release archive, extract it, and start the GUI:

```bash
tar -xzf litearm-zero-v0.1.2-linux-x86_64.tar.gz
cd litearm-zero-v0.1.2
./litearm-zero --port /dev/ttyACM0
```

The archive is self-contained: Python and PyQt5 are bundled, so the target machine needs no runtime.

To run from source:

```bash
cd litearm-auto-zero
python3 usbcan_zero_gui.py --port /dev/ttyACM0
```

Do not control the motor bus from a second program while the tool is running.

## 2. Keys

| Key | Action |
|---|---|
| `E` | Enable the arm, clear latched faults, and hold the current pose |
| `A` | Auto-zero all joints (J7→J1), then keep holding |
| `1`–`7` | Idle: disable that joint for manual zeroing. Holding: select that joint |
| `+` / `-` | Hold to jog, release to stop (J1 by default) |
| `H` | Move every joint to q≈0 |
| Same digit / `Enter` | Write the zero point (manual mode, or the selected joint while holding) |
| `Esc` | Cancel manual zeroing or the joint selection |
| `D` | Disable the arm immediately |
| `Q` | Quit |

The `J1`–`J7`, `[-]`, `[+]`, `[写零]`, `[取消]`, `[E]`, `[A]`, `[H]`, and `[D]` buttons perform the same actions as the keys.

## 3. Logs

Every line shown in the window, including status tables and tracebacks, is appended to:

```text
logs/zero-YYYYMMDD-HHMMSS.log
```

The directory sits next to the executable; if it is not writable, the tool falls back to `~/litearm-zero-logs/`. Each line is flushed immediately, so the record survives a crash or power loss.

## 4. Command line (not the default)

`usbcan_zero.py` is the command-line entry point. The calibration engine is the
`litearm_auto_zero` package (section 5). The CLI is kept for debugging and
automation; operations must use the GUI.

```bash
python3 usbcan_zero.py --port /dev/ttyACM0
```

Useful flags:

| Flag | Purpose |
|---|---|
| `--axis 1..7` | Zero a single joint |
| `--axes 7,6,5,4,3,2,1` | Set the zeroing order |
| `--seek-only` | Find the stops and compute q_zero without writing the motor |
| `--manual-zero 1..7` | Run the single-joint manual zeroing flow |
| `--status` | Read and print the state of every joint, then exit |

## 5. Python library

The `litearm_auto_zero` package is the reusable engine. It runs on a
`litearm.Arm` that the host already owns: it widens the RAM soft limits,
streams MIT hold frames and restores the limits on close, but it never opens
or closes the host's arm.

```bash
cd litearm-auto-zero
python3 -m pip install -e .
```

```python
import litearm
from litearm_auto_zero import ZeroingSession

arm = litearm.Arm().connect("/dev/ttyACM0")
session = ZeroingSession(arm)          # optional: options=, on_event=, stop_event=
try:
    # Confirm the arm is supported first; this disables it if it was enabled.
    session.open(disable_if_enabled=True)
    results = session.auto_zero([7, 6, 5, 4, 3, 2, 1])
    # auto_zero() leaves the arm holding. Support it, then disable:
    session.disable()
finally:
    session.close()                    # restores limits; does not close arm
arm.close()
```

- `ZeroingOptions` carries the seek speed, settle time, J4 back-off and frame
  rate. `on_event` receives `ZeroingEvent` records (phase, axis, side, q, code).
- Manual zeroing: `manual_begin(axis)`, `manual_set_jog(±1/0)` and
  `manual_tick()` at 50–100 Hz, then `manual_write()` or `manual_cancel()`.
  `manual_write()` leaves the arm holding until the host calls `disable()`.
  The legacy `manual_zero_axis()` helper is prompt-driven (it waits through
  `ui.wait_enter_holding()`, whose result is `write`, `cancel` or `eof`) and
  disables the arm 3 s after writing.
- The engine requires firmware 1.14.2 or newer and a 7-joint arm. `open()` raises
  `ZeroingError` subclasses such as `FirmwareTooOldError`, `ArmEnabledError` and
  `PreflightError`; `ZeroingCancelled` unwinds a stop request. Per-axis failures are
  returned in `results` with a status, `code` and `detail`.
- Only the library is installed by default. The standalone GUI needs the
  `gui` extra (`PyQt5`); real hardware needs `litearm-python` (the `robot` extra).

## 6. Build from source

```bash
cd litearm-auto-zero
./build.sh
```

The script produces the single-file executable `dist/litearm-zero` with PyInstaller. If PyInstaller reports `pathlib is an obsolete backport`, remove the conda `pathlib` backport package from the build environment before running it.

To run the tests without hardware:

```bash
cd litearm-auto-zero
PYTHONPATH=src python3 -m unittest discover -s tests
# or: python3 -m pip install -e ".[test]" && python3 -m pytest
```

## 7. Safety notes

- The STM32 firmware or another program must not control the motor bus while the tool runs. Do not run the CLI and GUI at the same time.
- Writing a zero point is irreversible (`0xFE` then `0xAA`). Writing it briefly disables the whole arm while the firmware executes `0x0C`; support the arm and keep it fixed to the bracket first.
- Auto-zero drives every joint into both hard stops. Clear the workspace and check for obstructions before you press `A`.
- A latched `0xB`/`0xC` over-temperature code is cleared once only when the measured MOS and coil temperatures are both below 70 °C. A real over-temperature is rejected with a cooling message.
