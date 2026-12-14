#include "elrs_remote.h"

#include <math.h>
#include <stddef.h>

#include "chassis_config.h"
#include "elrs_crsf.h"
#include "user_math.h"

/* 调试器监视用：当前遥控计算出的目标底盘指令 */
static ChassisCmd_t remote_cmd_preview;

/* 对归一化摇杆量（-1.0 ~ 1.0）加死区并线性重映射到满量程 */
static float ELRS_Remote_ApplyDeadzone(float value)
{
    float mag;

    value = Math_Clamp(value, -1.0f, 1.0f);
    mag = fabsf(value);
    if (mag <= ELRS_STICK_DEADZONE)
    {
        return 0.0f;
    }

    mag = (mag - ELRS_STICK_DEADZONE) / (1.0f - ELRS_STICK_DEADZONE);

    return (value >= 0.0f) ? mag : -mag;
}

/* 将 ELRS 遥控原始通道值转换为底盘目标指令 */
void ELRS_Remote_Update(uint32_t now_tick, ChassisCmd_t *cmd)
{
    uint16_t channels[ELRS_CRSF_CHANNEL_COUNT];
    float sa_norm;
    float vx_norm;
    float vy_norm;
    float wz_norm;

    if (cmd == NULL)
    {
        return;
    }

    /* 默认给无力与零速度，离线或未使能直接返回 */
    cmd->mode = CHASSIS_MODE_RELAX;
    cmd->vx_mps = 0.0f;
    cmd->vy_mps = 0.0f;
    cmd->wz_dps = 0.0f;

    if (ELRS_CRSF_IsOnline(now_tick) == 0U)
    {
        remote_cmd_preview = *cmd;
        return;
    }

    /* 原子拷贝同一帧的 16 通道数据，防止各轴来自不同帧 */
    ELRS_CRSF_GetChannels(channels);
    sa_norm = ELRS_CRSF_RawToNormalized(channels[ELRS_CH_ENABLE - 1U]);

    /* SA 拨杆向上（接近 -1.0）为使能，其余位置一律无力锁定 */
    if (sa_norm >= -ELRS_SWITCH_THRESHOLD)
    {
        remote_cmd_preview = *cmd;
        return;
    }

    /* 通道归一化并消除死区：
     * CH3（右摇杆上下）：上推为正 -> 车体向前（+vx）
     * CH4（右摇杆左右）：右推为正 -> 车体向右（-vy，因底盘坐标系向左为正）
     * CH2（左摇杆左右）：右推为正 -> 顺时针旋转（-wz，因底盘坐标系逆时针为正） */
    vx_norm = ELRS_Remote_ApplyDeadzone(
        ELRS_CRSF_RawToNormalized(channels[ELRS_CH_VX - 1U]));
    vy_norm = -ELRS_Remote_ApplyDeadzone(
        ELRS_CRSF_RawToNormalized(channels[ELRS_CH_VY - 1U]));
    wz_norm = -ELRS_Remote_ApplyDeadzone(
        ELRS_CRSF_RawToNormalized(channels[ELRS_CH_WZ - 1U]));

    cmd->mode = CHASSIS_MODE_NORMAL;
    cmd->vx_mps = vx_norm * CHASSIS_VX_MAX_MPS;
    cmd->vy_mps = vy_norm * CHASSIS_VY_MAX_MPS;
    cmd->wz_dps = wz_norm * CHASSIS_WZ_MAX_DPS;

    remote_cmd_preview = *cmd;
}
