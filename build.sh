#!/usr/bin/env bash
# 构建单文件可执行程序：内置 Python 与 PyQt5，目标机无需安装 Python/PyQt。
# 产物：dist/litearm-zero
#
# 若 PyInstaller 报 “pathlib is an obsolete backport”，在构建环境移除
# 该回填包（PyInstaller 官方提示：conda remove pathlib）后再执行。
set -euo pipefail
cd "$(dirname "$0")"

python3 -m PyInstaller --noconfirm --clean --onefile --windowed \
  --name litearm-zero \
  --paths src \
  --collect-submodules litearm_auto_zero \
  --hidden-import termios \
  --hidden-import litearm \
  --hidden-import litearm.errors \
  --hidden-import serial \
  --hidden-import serial.serialposix \
  --hidden-import serial.tools.list_ports \
  --hidden-import serial.tools.list_ports_common \
  --hidden-import serial.tools.list_ports_posix \
  --hidden-import serial.tools.list_ports_linux \
  --exclude-module msvcrt \
  usbcan_zero_gui.py
