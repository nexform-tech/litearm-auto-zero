"""Hardware and control constants for LiteArm zeroing."""

from __future__ import annotations

# ── STM32 USB CDC identity / firmware requirement ────────────────────────────
CDC_VID = 0x1D50
CDC_PID = 0x606F
FW_MIN_VERSION = (1, 14, 2)   # 0x0C 电机标零 + 0x23 放宽软限位到 ±PMAX

# ── Legacy SLCAN CLI options (kept so existing command lines keep working) ───
SERIAL_BAUD = 115200
CAN_BITRATE = "S8"
BITRATE_NAME = {
    "S0": "10k", "S1": "20k", "S2": "50k", "S3": "100k",
    "S4": "125k", "S5": "250k", "S6": "500k", "S7": "800k", "S8": "1M",
}

# ── Motor error codes ────────────────────────────────────────────────────────
ERR_TEXT = {
    0x0: "失能", 0x1: "已使能", 0x7: "固件关节故障锁存", 0x8: "过压",
    0x9: "欠压", 0xA: "过流", 0xB: "MOS 过温", 0xC: "线圈过温",
    0xD: "通讯超时(空闲锁存)", 0xE: "过载",
}
ERR_FW_FAULT = 0x7

# 0xB/0xC 是锁存码，但反馈里的温度是电机内部模型估算值（绕组热点），
# 物理壳体温度可能只有 30~50℃。低于此值才允许 0xFB 清一次。
TEMP_CLEAR_LIMIT = 70.0

# ── Arm model and joint limits ───────────────────────────────────────────────
ALL_IDS = (1, 2, 3, 4, 5, 6, 7)
DEFAULT_AXES = (7, 6, 5, 4, 3, 2, 1)

# 7 轴默认型号（与固件 defaults.c / litearm.yaml 一致）
DEFAULT_MODELS = {
    1: "DM6248P", 2: "DM6248P",
    3: "DM4340P", 4: "DM4340P",
    5: "DM4310P", 6: "DM4310P", 7: "DM4310P",
}

# 型号 → MIT 定点量程 (Q_MAX, DQ_MAX, TAU_MAX)。
# 依据 litearm-stm32 defaults.c（1.12.4 SE/P 表）：J1/J2 TMAX 120、
# J3/J4 TMAX 40、J5~J7 TMAX 12.5。若电机 RID_TMAX 不同须改这里。
MODEL_LIMITS = {
    "DM6248P": (12.566, 20.0, 120.0),
    "DM4340P": (12.5, 10.0, 40.0),
    "DM4310P": (12.5, 30.0, 12.5),
    # 兼容非 P 版命名（量程按官方 MIT 表；换机时请先核对 RID_TMAX）
    "DM4340": (12.5, 10.0, 28.0),
    "DM4310": (12.5, 30.0, 10.0),
}

# 名义挡块角（rad，相对 URDF 零位；direction=+1、zero_offset=0 时与电机
# 反馈 q 同坐标系）。来自固件仓 1.14.2 设计文档。
STOPS = {
    1: (-2.827433, +2.827433),
    2: (-1.745329, +1.745329),
    3: (-2.827433, +2.827433),
    4: (-3.089233, +0.034907),   # J4 正侧仅 ~2°，单侧参考：撞正向、退 backoff
    5: (-2.827433, +2.827433),
    6: (-1.570796, +1.570796),
    7: (-1.570796, +1.570796),
}
SIDES = {
    1: (-1, +1), 2: (-1, +1), 3: (-1, +1), 4: (+1,),
    5: (-1, +1), 6: (-1, +1), 7: (-1, +1),
}

# 每轴默认推进参数 (seek_kp, tau_seek)：大/重力关节用更大的位置刚度。
PER_AXIS_GAIN = {
    1: (100.0, 1.0), 2: (150.0, 1.5), 3: (100.0, 1.0), 4: (100.0, 1.0),
    5: (60.0, 0.5), 6: (60.0, 0.5), 7: (60.0, 0.5),
}

# 其余轴刚性保持的 kp/kd（固件 defaults.c 的 mit_kp/mit_kd）。
HOLD_GAIN = {
    1: (400.0, 5.0), 2: (400.0, 5.0), 3: (300.0, 4.0), 4: (300.0, 5.0),
    5: (50.0, 2.5), 6: (50.0, 2.5), 7: (50.0, 2.5),
}

# ── Seek / verify tuning ─────────────────────────────────────────────────────
SEEK_LEAD = 0.12         # 目标最多领先实测（rad）：出力封顶 ≈ seek_kp × SEEK_LEAD
MOVE_EPS = 0.002         # 朝 dir 有进展的位移阈值（rad）
STALL_TIME = 0.5         # 满力后连续这么久无进展 → 认定触限（秒）
KI = 60.0                # 积分前馈增益（仿固件，爬静摩擦）
I_MAX = 4.0              # 积分限幅（Nm）
SEEK_TIMEOUT = 60.0      # 单侧巡视时间上限（秒）
VERIFY_TOL = 0.02        # 设零后 q 的验收阈值（rad）
FEEDBACK_TIMEOUT = 0.30  # 控制中某轴超过这么久无反馈 → 判掉线

KP_MAX = 500.0           # 达妙 MIT 帧 kp 定点量程
KD_MAX = 5.0             # 达妙 MIT 帧 kd 定点量程

# ── Manual jog (used by the interactive hosts and ZeroingSession) ────────────
JOG_LEAD = 0.05          # 指令目标最多领先实测，避免堵转时出力过大
JOG_DEADMAN = 0.5        # 秒；超过这么久没收到按键心跳就停
JOG_STOP_DELAY = 0.08    # 松开后延迟失能点动轴（秒）
