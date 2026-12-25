# -*- coding: utf-8 -*-
"""
可调参数表、波形通道约定，以及从固件的 *_config.h 读当前写死的值。

参数 ID 和 firmware/common/rm_tuner_protocol.h 的 RMT_P_* 一一对应；云台那 31 个和 C 板
Gimbal_test_JM/App/gimbal/gimbal.c 的 gimbal_params 是同一张表，范围也一样（tests 里都有对照）。
底盘、发射、恒温的参数车上还没接，车端回“没有这个参数”。
参数的“工程值”只从 config 头里读，这里不另存一份：config.h 改了，上位机下次启动就跟着变。
"""

import re
import sys
from dataclasses import dataclass, asdict
from pathlib import Path
from typing import Dict, List, Optional, Tuple

# config 头在仓库里的位置（相对 RM_Infantry 根目录）。云台、发射、恒温是 C 板上的工程
HEADER_PATHS = {
    "gimbal_config.h": "Gimbal/Gimbal_test_JM/App/gimbal/gimbal_config.h",
    "shoot_config.h": "Gimbal/Gimbal_test_JM/App/shoot/shoot_config.h",
    "ins_config.h": "Gimbal/Gimbal_test_JM/App/ins/ins_config.h",
    "chassis_config.h": "Chassis/Chassis_3508/App/chassis_config.h",
}


@dataclass(frozen=True)
class Param:
    pid: int
    macro: str
    header: str
    group: str
    sub: str
    name: str
    unit: str
    lo: float
    hi: float
    step: float
    decimals: int
    lock: str = ""      # 非空时界面上要先解锁才能改：标定量、安全限幅
    desc: str = ""


GROUPS: List[Tuple[str, str]] = [
    ("yaw", "云台 Yaw"),
    ("pitch", "云台 Pitch"),
    ("gimbal", "共用 / IMU"),
    ("chassis", "底盘"),
    ("shoot", "发射"),
]

CALIB = "标定量"
SAFETY = "安全限幅"

G, S, I, C = "gimbal_config.h", "shoot_config.h", "ins_config.h", "chassis_config.h"

PARAMS: List[Param] = [
    # 云台 Yaw
    Param(0x0101, "GIMBAL_YAW_ANGLE_KP", G, "yaw", "角度环", "Kp", "dps/deg", 0, 40, 0.5, 2,
          desc="角度误差（°）→ 目标角速度（°/s）"),
    Param(0x0102, "GIMBAL_YAW_ANGLE_KI", G, "yaw", "角度环", "Ki", "dps/(deg·s)", 0, 10, 0.05, 3),
    Param(0x0103, "GIMBAL_YAW_ANGLE_KD", G, "yaw", "角度环", "Kd", "dps·s/deg", 0, 5, 0.01, 3,
          desc="对测量值微分"),
    Param(0x0104, "GIMBAL_YAW_SPEED_KP", G, "yaw", "速度环", "Kp", "A/dps", 0, 0.1, 0.001, 4,
          desc="角速度误差（°/s）→ 电流（A）。IMU 模式下 0.022（角度环 12、Ki 0.18）停稳时高频自激"),
    Param(0x0105, "GIMBAL_YAW_SPEED_KI", G, "yaw", "速度环", "Ki", "A/(dps·s)", 0, 2, 0.01, 3,
          desc="改 Ki 时车端把积分按比例缩放，I 项（电流）不跳"),
    Param(0x0106, "GIMBAL_YAW_SPEED_KD", G, "yaw", "速度环", "Kd", "A·s/dps", 0, 0.01, 0.0002, 4,
          desc="编码器模式下转速一格 5.7°/s，加 Kd 每跳一格出一个尖峰"),
    Param(0x0107, "GIMBAL_YAW_INERTIA_KGM2", G, "yaw", "前馈", "转动惯量 J", "kg·m²", 0, 0.15, 0.001, 4,
          desc="加速度前馈：电流 = J × 斜坡角加速度 / Kt（0.81 N·m/A），0 为不加"),
    Param(0x0108, "GIMBAL_YAW_FRICTION_FF", G, "yaw", "前馈", "库仑摩擦", "A", 0, 0.5, 0.01, 3,
          desc="按电机相对底盘的转速，在 ±过渡带内线性过渡。按实测摩擦的 80% 左右给，补过头低速会来回找"),
    Param(0x0109, "GIMBAL_YAW_VISCOUS_FF", G, "yaw", "前馈", "粘滞摩擦", "A/dps", 0, 0.02, 0.0005, 4),
    Param(0x010A, "GIMBAL_YAW_FRICTION_BAND_DPS", G, "yaw", "前馈", "摩擦过渡带", "dps", 1, 50, 1, 1,
          desc="电机转速一格 5.7°/s，带太窄电流会来回跳"),
    Param(0x010B, "GIMBAL_YAW_ZERO_RAD", G, "yaw", "标定", "中值", "rad", -3.1416, 3.1416, 0.001, 4, CALIB,
          desc="枪口朝车头时电机的角度读数。底盘板也用这个宏，写回 config.h 后两块板都要重烧"),
    Param(0x010C, "GIMBAL_YAW_MIN_DEG", G, "yaw", "标定", "软限位下限", "deg", -180, 0, 1, 1, CALIB,
          desc="−180 / 180 为 360° 不限位"),
    Param(0x010D, "GIMBAL_YAW_MAX_DEG", G, "yaw", "标定", "软限位上限", "deg", 0, 180, 1, 1, CALIB,
          desc="−180 / 180 为 360° 不限位"),

    # 云台 Pitch。两个模式的反馈都是电机编码器
    Param(0x0201, "GIMBAL_PITCH_ANGLE_KP", G, "pitch", "角度环", "Kp", "dps/deg", 0, 30, 0.5, 2),
    Param(0x0202, "GIMBAL_PITCH_ANGLE_KI", G, "pitch", "角度环", "Ki", "dps/(deg·s)", 0, 10, 0.05, 3),
    Param(0x0203, "GIMBAL_PITCH_ANGLE_KD", G, "pitch", "角度环", "Kd", "dps·s/deg", 0, 5, 0.01, 3),
    Param(0x0204, "GIMBAL_PITCH_SPEED_KP", G, "pitch", "速度环", "Kp", "A/dps", 0, 0.08, 0.0005, 4,
          desc="角速度误差（°/s）→ 电流（A）。电机转速一格 5.7°/s，跳一格电流就跳 Kp × 5.7"),
    Param(0x0205, "GIMBAL_PITCH_SPEED_KI", G, "pitch", "速度环", "Ki", "A/(dps·s)", 0, 1.5, 0.01, 3,
          desc="pitch 静摩擦大（动摩擦约 0.33 A），太小会差一点停住不动"),
    Param(0x0206, "GIMBAL_PITCH_SPEED_KD", G, "pitch", "速度环", "Kd", "A·s/dps", 0, 0.01, 0.0002, 4,
          desc="转速一格 5.7°/s，加 Kd 每跳一格出一个尖峰"),
    Param(0x0207, "GIMBAL_PITCH_GRAVITY_FF", G, "pitch", "前馈", "重力前馈", "A", -1.5, 1.5, 0.01, 3,
          desc="水平时抵消重力的电流，按 cos(pitch) 缩放。匀速扫出来 0.43"),
    Param(0x020C, "GIMBAL_PITCH_FRICTION_FF", G, "pitch", "前馈", "库仑摩擦", "A", 0, 0.5, 0.01, 3,
          desc="按斜坡速度的方向给，斜坡停了就没有；过渡带内线性过渡。实测动摩擦约 0.33 A，按保守比例给"),
    Param(0x020D, "GIMBAL_PITCH_FRICTION_BAND_DPS", G, "pitch", "前馈", "摩擦过渡带", "dps", 1, 200, 1, 1,
          desc="斜坡速度到这么快时摩擦前馈给满"),
    Param(0x0208, "GIMBAL_PITCH_INERTIA_KGM2", G, "pitch", "前馈", "转动惯量 J", "kg·m²", 0, 0.1, 0.001, 4,
          desc="阶跃估出来约 0.009。没有摩擦前馈时加它，往下的阶跃会停在离目标 0.85° 处"),
    Param(0x0209, "GIMBAL_PITCH_ZERO_RAD", G, "pitch", "标定", "中值", "rad", -3.1416, 3.1416, 0.001, 4, CALIB,
          desc="炮管水平时电机的角度读数"),
    Param(0x020A, "GIMBAL_PITCH_MIN_DEG", G, "pitch", "标定", "软限位下限", "deg", -60, 0, 0.5, 1, CALIB,
          desc="机械最下约 −17.0°，留了约 3°"),
    Param(0x020B, "GIMBAL_PITCH_MAX_DEG", G, "pitch", "标定", "软限位上限", "deg", 0, 60, 0.5, 1, CALIB,
          desc="机械最上约 +5.7°，留了约 3°"),

    # 云台共用、IMU 恒温
    Param(0x0301, "GIMBAL_CURRENT_LIMIT", G, "gimbal", "云台共用", "电流限幅", "A", 0.2, 5.5, 0.1, 2, SAFETY,
          desc="PID 加前馈的总电流，两个轴共用；同时是速度环的积分限幅。约 0.81 N·m/A"),
    Param(0x0302, "GIMBAL_SPEED_LIMIT_DPS", G, "gimbal", "云台共用", "角速度限幅", "dps", 30, 720, 10, 0,
          desc="角度环输出加速度前馈以后的上限，两个轴共用"),
    Param(0x0303, "GIMBAL_RAMP_DEG_PER_MS", G, "gimbal", "云台共用", "斜坡最大速度", "deg/ms", 0.01, 1, 0.01, 3,
          desc="每个 1 ms 周期最多走多少度，×1000 即 °/s"),
    Param(0x0304, "GIMBAL_RAMP_ACCEL_DPS2", G, "gimbal", "云台共用", "斜坡最大加速度", "deg/s²", 100, 5000, 50, 0,
          desc="要的电流约 J × 加速度 / Kt，要比电流限幅小，留出摩擦和速度环的余量"),
    Param(0x0305, "GIMBAL_SPEED_FF_RATIO", G, "gimbal", "云台共用", "速度前馈系数", "", 0, 1.5, 0.05, 2,
          desc="斜坡速度乘它加到速度环目标上；1 为完整前馈，0 为关闭"),
    Param(0x0601, "INS_TEMP_TARGET_C", I, "gimbal", "BMI088 恒温", "目标温度", "℃", 25, 55, 0.5, 1,
          desc="比不加热时的板温高 15~20 ℃"),
    Param(0x0602, "INS_TEMP_PID_KP", I, "gimbal", "BMI088 恒温", "Kp", "1/℃", 0, 2, 0.02, 3,
          desc="温度误差 → 占空比 0~1（1 为满功率 0.58 W），100 ms 算一次"),
    Param(0x0603, "INS_TEMP_PID_KI", I, "gimbal", "BMI088 恒温", "Ki", "1/(℃·s)", 0, 0.5, 0.005, 4),

    # 底盘（F405 板，4 × M3508 全向轮）
    Param(0x0401, "CHASSIS_SPEED_KP", C, "chassis", "轮速环", "Kp", "raw/rpm", 0, 25, 0.2, 2,
          desc="转子 rpm 误差 → C620 电流（±16384 = ±20 A）"),
    Param(0x0402, "CHASSIS_SPEED_KI", C, "chassis", "轮速环", "Ki", "raw/(rpm·s)", 0, 150, 1, 1,
          desc="电机层把 I 项限在 ±1000（约 1.2 A）"),
    Param(0x0403, "CHASSIS_SPEED_KD", C, "chassis", "轮速环", "Kd", "raw·s/rpm", 0, 2, 0.02, 3),
    Param(0x0404, "CHASSIS_CURRENT_LIMIT", C, "chassis", "轮速环", "电流限幅", "raw", 500, 16000, 200, 0, SAFETY,
          desc="±16384 = ±20 A；果园机器人最后用 8000"),
    Param(0x0405, "CHASSIS_WHEEL_MAX_RPM", C, "chassis", "运动", "转子转速上限", "rpm", 1000, 9200, 100, 0,
          desc="任一个轮子超过就四个一起等比例缩小（24 V 空载约 9256）"),
    Param(0x0406, "CHASSIS_FOLLOW_KP", C, "chassis", "运动", "跟随 Kp", "dps/deg", 0, 15, 0.2, 2,
          desc="wz = Kp × 云台相对角；主机模型里 5 以内不超调"),
    Param(0x0407, "CHASSIS_FOLLOW_MAX_DPS", C, "chassis", "运动", "跟随最大角速度", "dps", 30, 540, 10, 0),
    Param(0x0408, "CHASSIS_SPIN_DPS", C, "chassis", "运动", "小陀螺角速度", "dps", 0, 360, 5, 1,
          desc="正为俯视逆时针"),
    Param(0x0409, "CHASSIS_ACCEL_MPS2", C, "chassis", "运动", "平移加速度", "m/s²", 0.5, 15, 0.1, 2,
          desc="按速度向量的长度限"),
    Param(0x040A, "CHASSIS_WZ_ACCEL_DPS2", C, "chassis", "运动", "旋转角加速度", "deg/s²", 60, 2000, 20, 0),
    Param(0x040B, "CHASSIS_WHEEL_RADIUS_M", C, "chassis", "几何", "轮子半径", "m", 0.03, 0.15, 0.001, 4, CALIB),
    Param(0x040C, "CHASSIS_ROTATE_RADIUS_M", C, "chassis", "几何", "旋转半径", "m", 0.1, 0.5, 0.005, 3, CALIB,
          desc="轮心到底盘中心的距离"),

    # 发射（C 板 CAN2：2 × M3508 摩擦轮 + M2006 拨弹）
    Param(0x0501, "SHOOT_FRICTION_SPEED_KP", S, "shoot", "摩擦轮", "Kp", "raw/rpm", 0, 25, 0.2, 2),
    Param(0x0502, "SHOOT_FRICTION_SPEED_KI", S, "shoot", "摩擦轮", "Ki", "raw/(rpm·s)", 0, 150, 1, 1),
    Param(0x0503, "SHOOT_FRICTION_SPEED_KD", S, "shoot", "摩擦轮", "Kd", "raw·s/rpm", 0, 2, 0.02, 3),
    Param(0x0504, "SHOOT_FRICTION_CURRENT_LIMIT", S, "shoot", "摩擦轮", "电流限幅", "raw", 1000, 16000, 200, 0,
          SAFETY, desc="C620 ±16384 = ±20 A，只影响起转快慢"),
    Param(0x0505, "SHOOT_FRICTION_READY_ERR_RPM", S, "shoot", "摩擦轮", "就绪误差", "rpm", 20, 1000, 10, 0,
          desc="两个摩擦轮误差都小于它才开始计就绪"),
    Param(0x0506, "SHOOT_FRICTION_READY_HOLD_MS", S, "shoot", "摩擦轮", "就绪保持", "ms", 20, 1000, 10, 0,
          desc="连续达标这么久才允许拨弹，掉出去一次重新计"),
    Param(0x0507, "SHOOT_FEEDER_SPEED_KP", S, "shoot", "拨弹轮", "Kp", "raw/rpm", 0, 20, 0.2, 2),
    Param(0x0508, "SHOOT_FEEDER_SPEED_KI", S, "shoot", "拨弹轮", "Ki", "raw/(rpm·s)", 0, 150, 1, 1),
    Param(0x0509, "SHOOT_FEEDER_SPEED_KD", S, "shoot", "拨弹轮", "Kd", "raw·s/rpm", 0, 2, 0.02, 3),
    Param(0x050A, "SHOOT_FEEDER_POS_KP", S, "shoot", "退弹位置环", "Kp", "rpm/deg", 0, 400, 5, 1,
          desc="输出轴角度误差 → 转子 rpm；100 时差 20° 以上就顶到限速"),
    Param(0x050B, "SHOOT_FEEDER_POS_KI", S, "shoot", "退弹位置环", "Ki", "rpm/(deg·s)", 0, 50, 0.5, 2),
    Param(0x050C, "SHOOT_FEEDER_POS_KD", S, "shoot", "退弹位置环", "Kd", "rpm·s/deg", 0, 10, 0.1, 2),
    Param(0x050D, "SHOOT_FEEDER_POS_SPEED_LIMIT", S, "shoot", "退弹位置环", "限速", "rpm", 200, 6000, 100, 0,
          desc="转子 rpm；2000 约为输出轴 55 rpm"),
    Param(0x050E, "SHOOT_FEEDER_CURRENT_LIMIT", S, "shoot", "拨弹轮", "电流限幅", "raw", 500, 9500, 100, 0, SAFETY,
          desc="C610 ±10000 = ±10 A；卡弹电流阈值必须比它小"),
    Param(0x050F, "SHOOT_JAM_CURRENT", S, "shoot", "卡弹", "电流阈值", "raw", 500, 9000, 100, 0,
          desc="电流 ≥ 它且转速 < 转速阈值，持续判定时间算卡一次"),
    Param(0x0510, "SHOOT_JAM_SPEED_RPM", S, "shoot", "卡弹", "转速阈值", "rpm", 20, 2000, 20, 0),
    Param(0x0511, "SHOOT_JAM_DETECT_MS", S, "shoot", "卡弹", "判定时间", "ms", 20, 500, 10, 0),
    Param(0x0512, "SHOOT_JAM_REVERSE_DEG", S, "shoot", "卡弹", "退弹角度", "deg", 5, 120, 1, 1,
          desc="输出轴角度；8 格拨盘一格 45°"),
]

PARAMS_BY_ID: Dict[int, Param] = {p.pid: p for p in PARAMS}

# 波形组：车端按组回传 8 个通道，顺序照下表（组 0、1 和 gimbal.h 的 Gimbal_GetWave 一致，组 4 和 tuner.c 的
# Tuner_GetImuWave 一致；底盘、发射车上还没接）。能发激励的组通道 0 是指令、通道 1 是实际值。
# 单位相同的通道在示波器里画在同一栏。
WAVE_GROUPS: List[dict] = [
    {"id": 0, "name": "云台 Yaw", "ch": [
        ["指令角", "deg"], ["实际角", "deg"], ["斜坡目标角", "deg"], ["目标角速度", "dps"],
        ["实际角速度", "dps"], ["输出电流", "A"], ["前馈合计", "A"], ["速度环 I 项", "A"]]},
    {"id": 1, "name": "云台 Pitch", "ch": [
        ["指令角", "deg"], ["实际角", "deg"], ["斜坡目标角", "deg"], ["目标角速度", "dps"],
        ["实际角速度", "dps"], ["输出电流", "A"], ["前馈合计", "A"], ["速度环 I 项", "A"]]},
    {"id": 2, "name": "底盘", "ch": [
        ["目标轮速", "rpm"], ["前左 FL", "rpm"], ["前右 FR", "rpm"], ["后右 BR", "rpm"],
        ["后左 BL", "rpm"], ["FL 电流", "raw"], ["FR 电流", "raw"], ["底盘 wz", "dps"]]},
    {"id": 3, "name": "发射", "ch": [
        ["摩擦目标", "rpm"], ["摩擦轮 1", "rpm"], ["摩擦轮 2", "rpm"], ["拨弹目标", "rpm"],
        ["拨弹转速", "rpm"], ["拨弹电流", "raw"], ["摩擦 1 电流", "raw"], ["卡弹状态", ""]]},
    {"id": 4, "name": "IMU", "ch": [
        ["IMU yaw", "deg"], ["编码器 yaw", "deg"], ["车头朝向", "deg"], ["IMU pitch", "deg"],
        ["编码器 pitch", "deg"], ["yaw 角速度", "dps"], ["pitch 角速度", "dps"], ["温度", "℃"]]},
]

# 激励对象：发激励时切到对应波形组；cmd / act / ramp / cur 是分析响应用的通道号，
# band 是“稳定”的最小绝对误差带，limit 是电流限幅参数（算顶限幅占比），
# limits 是软限位的参数（发之前查会不会走出去；指令和软限位同一个坐标系的轴才写）
EXCITE_AXES: List[dict] = [
    {"id": 0, "name": "云台 Yaw", "unit": "deg", "group": 0, "cmd": 0, "act": 1, "ramp": 2, "cur": 5,
     "limit": 0x0301, "band": 0.1, "amps": [2, 5, 10, 30], "amp": 10},
    {"id": 1, "name": "云台 Pitch", "unit": "deg", "group": 1, "cmd": 0, "act": 1, "ramp": 2, "cur": 5,
     "limits": [0x020A, 0x020B], "limit": 0x0301, "band": 0.1, "amps": [1, 2, 5], "amp": 2},
    {"id": 2, "name": "底盘轮速", "unit": "rpm", "group": 2, "cmd": 0, "act": 1, "cur": 5,
     "limit": 0x0404, "band": 20, "amps": [500, 1000, 3000], "amp": 1000},
    {"id": 3, "name": "摩擦轮", "unit": "rpm", "group": 3, "cmd": 0, "act": 1, "cur": 6,
     "limit": 0x0504, "band": 30, "amps": [2000, 5000, 7000], "amp": 5000},
    {"id": 4, "name": "拨弹轮", "unit": "rpm", "group": 3, "cmd": 3, "act": 4, "cur": 5,
     "limit": 0x050E, "band": 20, "amps": [500, 1500, 3000], "amp": 1500},
]


# ---------------------------------------------------------------- config 头

@dataclass
class ConfigEntry:
    macro: str
    value: float
    file: str       # 显示用的相对路径
    lineno: int
    line: str


_DEFINE = re.compile(r"^(\s*#\s*define\s+)([A-Za-z_]\w*)(\s+)(.*?)(\s*)((?:/\*.*|//.*)?)$")
_NUMBER = re.compile(r"^(\(?\s*)([-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?)([fFuUlL]*)(\s*\)?)$")


def _repo_roots():
    here = Path(__file__).resolve()
    yield here.parents[3]
    if getattr(sys, "frozen", False):
        yield Path(sys.executable).resolve().parents[3]


def _header_files() -> Tuple[Dict[str, Path], str]:
    """-> ({头文件名: 路径}, 来源说明)。优先读仓库里的源码，找不到再用打包时带进 exe 的那份。
    底盘头可以没有（底盘工程不在仓库里时），那一组就没有默认值。"""
    def present(files):
        required = all(f.is_file() for name, f in files.items() if name != "chassis_config.h")
        return {name: f for name, f in files.items() if f.is_file()} if required else {}

    for root in _repo_roots():
        files = present({name: root / rel for name, rel in HEADER_PATHS.items()})
        if files:
            return files, f"工程源码（{root}）"
    bundle = getattr(sys, "_MEIPASS", None)
    if bundle:
        files = present({name: Path(bundle) / "config" / name for name in HEADER_PATHS})
        if files:
            return files, "exe 打包时的快照（找不到工程源码）"
    return {}, "没找到 config 头"


def parse_defines(text: str, file: str) -> Dict[str, ConfigEntry]:
    out: Dict[str, ConfigEntry] = {}
    for lineno, line in enumerate(text.splitlines(), 1):
        m = _DEFINE.match(line)
        if not m:
            continue
        num = _NUMBER.match(m.group(4))
        if num:
            out[m.group(2)] = ConfigEntry(m.group(2), float(num.group(2)), file, lineno, line)
    return out


def read_config() -> Tuple[Dict[str, ConfigEntry], str]:
    files, source = _header_files()
    entries: Dict[str, ConfigEntry] = {}
    for name, path in files.items():
        entries.update(parse_defines(path.read_text(encoding="utf-8", errors="replace"), HEADER_PATHS[name]))
    return entries, source


def format_number(v: float) -> str:
    """float32 回读的值按 7 位有效数字写，0.013 不会写成 0.012999999"""
    s = f"{v:.7g}"
    if "e" in s or "E" in s:
        s = f"{v:.10f}".rstrip("0")
    if s.endswith("."):
        s += "0"
    if "." not in s:
        s += ".0"
    return "0.0" if s == "-0.0" else s


def define_line(entry: ConfigEntry, value: float) -> str:
    """把 config 头里这一行的数值换成 value，后缀、括号、注释和注释的列位置都照原样"""
    m = _DEFINE.match(entry.line)
    num = _NUMBER.match(m.group(4)) if m else None
    if not num:
        return f"#define {entry.macro} {format_number(value)}f"
    open_p, literal, suffix, close_p = num.groups()
    if "." in literal or "e" in literal.lower() or "f" in suffix.lower():
        text = format_number(value)
    else:
        text = str(int(round(value)))
    if value < 0 and not open_p:
        open_p, close_p = "(", ")"
    token = f"{open_p}{text}{suffix}{close_p}"
    prefix = m.group(1) + m.group(2) + m.group(3)
    comment = m.group(6)
    if not comment:
        return prefix + token
    old_col = len(prefix) + len(m.group(4)) + len(m.group(5))
    return prefix + token + " " * max(1, old_col - len(prefix) - len(token)) + comment


def describe() -> dict:
    """发给界面的静态信息：参数表、分组、波形组、激励对象、config 头的值"""
    entries, source = read_config()
    config = {k: {"value": e.value, "file": e.file, "lineno": e.lineno}
              for k, e in entries.items() if k in {p.macro for p in PARAMS}}
    return {
        "groups": GROUPS,
        "params": [asdict(p) for p in PARAMS],
        "wave_groups": WAVE_GROUPS,
        "excite_axes": EXCITE_AXES,
        "config": config,
        "config_source": source,
    }


def config_values() -> Dict[int, Optional[float]]:
    """{参数 ID: config 头里的值}，找不到的为 None"""
    entries, _ = read_config()
    return {p.pid: (entries[p.macro].value if p.macro in entries else None) for p in PARAMS}
