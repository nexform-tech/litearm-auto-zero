[English](README.md) | 简体中文

litearm-auto-zero 是 LITEARM 机械臂的标零引擎与工具。产线操作员在机械臂上支架后用它标定
各关节零点，测试工程师在调试时用它重标单个关节或点动整臂。**默认使用 GUI**；
命令行与 `litearm_auto_zero` Python 库共用同一套引擎。

# litearm-auto-zero

## 1. 运行 GUI（默认）

下载发布包，解压后启动 GUI：

```bash
tar -xzf litearm-zero-v0.1.2-linux-x86_64.tar.gz
cd litearm-zero-v0.1.2
./litearm-zero --port /dev/ttyACM0
```

发布包已内置 Python 与 PyQt5，目标机无需安装运行时。

从源码运行：

```bash
cd litearm-auto-zero
python3 usbcan_zero_gui.py --port /dev/ttyACM0
```

工具运行期间，不要让第二个程序同时控制电机总线。

## 2. 按键

| 按键 | 作用 |
|---|---|
| `E` | 使能整臂、清除锁存故障，并保持当前位姿 |
| `A` | 自动标零全部关节（J7→J1），结束后继续保持 |
| `1`–`7` | 待机时：该轴失能，供人工手动标零。保持时：选中该关节 |
| `+` / `-` | 按住点动，松开停止（默认 J1） |
| `H` | 全部关节回到 q≈0 |
| 同数字 / `Enter` | 写零点（手动模式，或保持时对选中关节） |
| `Esc` | 放弃手动标零或取消关节选择 |
| `D` | 立即失能整臂 |
| `Q` | 退出 |

`J1`–`J7`、`[-]`、`[+]`、`[写零]`、`[取消]`、`[E]`、`[A]`、`[H]`、`[D]` 按钮与按键等价。

## 3. 日志

窗口里的每一行输出（含状态表与异常栈）都会追加到：

```text
logs/zero-YYYYMMDD-HHMMSS.log
```

目录位于可执行文件旁；目录不可写时退回 `~/litearm-zero-logs/`。每行立即 flush，
程序崩溃或断电后仍可回查。

## 4. 命令行（不是默认方式）

`usbcan_zero.py` 是命令行入口，标定引擎位于 `litearm_auto_zero` 包（第 5 节）。
命令行只保留给调试与自动化；正常操作请使用 GUI。

```bash
python3 usbcan_zero.py --port /dev/ttyACM0
```

常用参数：

| 参数 | 作用 |
|---|---|
| `--axis 1..7` | 只标一个关节 |
| `--axes 7,6,5,4,3,2,1` | 指定标零顺序 |
| `--seek-only` | 只撞限位并计算 q_zero，不写电机零点 |
| `--manual-zero 1..7` | 单关节手动标零流程 |
| `--status` | 读取并打印全部关节状态后退出 |

## 5. Python 库

`litearm_auto_zero` 包是可复用的引擎。它运行在宿主已有的 `litearm.Arm` 上：
RAM 内放宽软限位、按控制拍发送 MIT 保持帧，并在关闭时恢复原限位；它不会打开或关闭
宿主的机械臂连接。

```bash
cd litearm-auto-zero
python3 -m pip install -e .
```

```python
import litearm
from litearm_auto_zero import ZeroingSession

arm = litearm.Arm().connect("/dev/ttyACM0")
session = ZeroingSession(arm)          # 可选参数：options=、on_event=、stop_event=
try:
    # 先确认机械臂已支撑；若当前已使能，这里会先失能
    session.open(disable_if_enabled=True)
    results = session.auto_zero([7, 6, 5, 4, 3, 2, 1])
    # auto_zero() 结束后整臂保持使能持位；托住后再失能
    session.disable()
finally:
    session.close()                    # 恢复软限位；不关闭 arm
arm.close()
```

- `ZeroingOptions` 设置推进速度、稳定等待、J4 退让角和控制频率；`on_event`
  接收 `ZeroingEvent`（phase、axis、side、q、code）。
- 手动标零：`manual_begin(axis)`、`manual_set_jog(±1/0)`、50–100 Hz 调用
  `manual_tick()`，然后 `manual_write()` 或 `manual_cancel()`。`manual_write()`
  写完后保持整臂，直到宿主调用 `disable()`。旧版 `manual_zero_axis()` 是交互式
  辅助函数：通过 `ui.wait_enter_holding()` 等待（返回 `write`、`cancel` 或
  `eof`），写完 3 秒后自动失能整臂。
- 引擎要求固件 1.14.2 或更高、7 轴机械臂。`open()` 会抛出 `ZeroingError` 子类
  （如 `FirmwareTooOldError`、`ArmEnabledError`、`PreflightError`）；
  `ZeroingCancelled` 表示停止请求。单轴失败由 `results` 中的 status、`code` 和
  `detail` 返回。
- 默认只安装库。独立 GUI 需要 `gui` extra（`PyQt5`）；真机需要
  `litearm-python`（`robot` extra）。

## 6. 从源码构建

```bash
cd litearm-auto-zero
./build.sh
```

脚本用 PyInstaller 生成单文件程序 `dist/litearm-zero`。如果 PyInstaller 报
`pathlib is an obsolete backport`，先在构建环境移除 conda 的 `pathlib` 回填包。

无硬件运行测试：

```bash
cd litearm-auto-zero
PYTHONPATH=src python3 -m unittest discover -s tests
# 或：python3 -m pip install -e ".[test]" && python3 -m pytest
```

## 7. 安全须知

- 工具运行期间，STM32 固件或其它程序不得同时控制电机总线；不要同时运行命令行和 GUI。
- 写零点不可逆（`0xFE` 后 `0xAA`）。写入时固件执行 `0x0C` 会短暂让整臂失能；请先固定并托住机械臂。
- 自动标零会让每个关节撞向两侧硬限位。按 `A` 前清空工作范围并确认无干涉。
- 锁存的 `0xB`/`0xC` 过温码，仅在实测 MOS 与线圈温度都低于 70 °C 时自动清一次；
  真过温会拒绝并提示冷却。
