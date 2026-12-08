English | [简体中文](README.zh-CN.md)

litearm-auto-zero is the zeroing tool for the LITEARM arm. Production-line
operators run it after mounting the arm on its bracket to calibrate every joint
zero, and test engineers use it to re-zero a single joint or jog the arm during
checkout. The GUI is the default interface; the command-line entry point is kept
for debugging and automation only.

# litearm-auto-zero

## 1. Run the GUI (default)

Download the release archive, extract it, and start the GUI:

```bash
tar -xzf litearm-zero-v0.1.1-linux-x86_64.tar.gz
cd litearm-zero-v0.1.1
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

`usbcan_zero.py` is the underlying engine. It is kept for debugging and automation; operations must use the GUI.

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

## 5. Build from source

```bash
cd litearm-auto-zero
./build.sh
```

The script produces the single-file executable `dist/litearm-zero` with PyInstaller. If PyInstaller reports `pathlib is an obsolete backport`, remove the conda `pathlib` backport package from the build environment before running it.

## 6. Safety notes

- The USB-SLCAN adapter must be the only controller on the motor bus.
- Writing a zero point is irreversible (`0xFE` then `0xAA`).
- Auto-zero drives every joint into both hard stops. Clear the workspace and check for obstructions before you press `A`.
- A latched `0xB`/`0xC` over-temperature code is cleared once only when the measured MOS and coil temperatures are both below 70 °C. A real over-temperature is rejected with a cooling message.
