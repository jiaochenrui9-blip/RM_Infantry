#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "chassis.h"
#include "chassis_config.h"
#include "elrs_crsf.h"
#include "robot.h"
#include "sim_hal.h"

/* 简易断言统计框架 */
static int g_pass_count = 0;
static int g_fail_count = 0;

#define EXPECT_TRUE(cond, msg)                                                  \
    do                                                                          \
    {                                                                           \
        if (cond)                                                               \
        {                                                                       \
            g_pass_count++;                                                     \
        }                                                                       \
        else                                                                    \
        {                                                                       \
            g_fail_count++;                                                     \
            printf("  [FAIL] %s (line %d)\n", (msg), __LINE__);                 \
        }                                                                       \
    } while (0)

#define EXPECT_NEAR(actual, expected, tol, msg)                                 \
    do                                                                          \
    {                                                                           \
        float _a = (actual);                                                    \
        float _e = (expected);                                                  \
        float _t = (tol);                                                       \
        if (fabsf(_a - _e) <= _t)                                               \
        {                                                                       \
            g_pass_count++;                                                     \
        }                                                                       \
        else                                                                    \
        {                                                                       \
            g_fail_count++;                                                     \
            printf("  [FAIL] %s: actual=%.4f, expected=%.4f, tol=%.4f (line %d)\n", \
                   (msg), _a, _e, _t, __LINE__);                                \
        }                                                                       \
    } while (0)

/* 计算 CRSF CRC8-DVB-S2（多项式 0xD5） */
static uint8_t Sim_CrsfCrc8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0U;

    while (len-- != 0U)
    {
        crc ^= *data++;
        for (uint8_t i = 0U; i < 8U; i++)
        {
            if ((crc & 0x80U) != 0U)
            {
                crc = (uint8_t)((crc << 1U) ^ 0xD5U);
            }
            else
            {
                crc = (uint8_t)(crc << 1U);
            }
        }
    }
    return crc;
}

/* 将 16 个 11-bit 通道值打包为标准 26 字节 CRSF RC_CHANNELS_PACKED 帧 */
static void Sim_PackCrsfRcFrame(const uint16_t ch[16], uint8_t out[26])
{
    uint8_t payload[22];

    memset(payload, 0, sizeof(payload));
    for (uint8_t i = 0U; i < 16U; i++)
    {
        uint32_t v = (uint32_t)(ch[i] & 0x07FFU);
        uint16_t bit_index = (uint16_t)i * 11U;
        uint8_t byte_index = (uint8_t)(bit_index >> 3U);
        uint8_t bit_offset = (uint8_t)(bit_index & 0x07U);

        payload[byte_index] |= (uint8_t)((v << bit_offset) & 0xFFU);
        if ((byte_index + 1U) < 22U)
        {
            payload[byte_index + 1U] |= (uint8_t)((v >> (8U - bit_offset)) & 0xFFU);
        }
        if ((byte_index + 2U) < 22U)
        {
            payload[byte_index + 2U] |= (uint8_t)((v >> (16U - bit_offset)) & 0xFFU);
        }
    }

    out[0] = 0xC8U; /* 地址：飞控/主控 */
    out[1] = 24U;   /* 长度：Type(1) + Payload(22) + CRC(1) */
    out[2] = 0x16U; /* 类型：RC Channels Packed */
    memcpy(&out[3], payload, 22U);
    out[25] = Sim_CrsfCrc8(&out[2], 23U);
}

/* 构造一组默认中位且 SA 处于锁定（拨下 1811）的通道数组 */
static void Sim_InitDefaultChannels(uint16_t ch[16])
{
    for (uint8_t i = 0U; i < 16U; i++)
    {
        ch[i] = ELRS_CRSF_VALUE_MID;
    }
    ch[ELRS_CH_ENABLE - 1U] = ELRS_CRSF_VALUE_MAX; /* SA 拨下 = 锁定 */
}

/* 向 USART1 注入一帧合法 CRSF 通道帧 */
static void Sim_SendCrsfChannels(const uint16_t ch[16])
{
    uint8_t frame[26];

    Sim_PackCrsfRcFrame(ch, frame);
    Sim_UART_InjectBytes(frame, (uint16_t)sizeof(frame));
}

/* 推进仿真指定毫秒数；send_rc != 0 时模拟 100 Hz 周期注入 CRSF 帧 */
static void Sim_RunMs(uint32_t ms, const uint16_t *ch, uint8_t send_rc)
{
    for (uint32_t t = 0U; t < ms; t++)
    {
        if ((send_rc != 0U) && (ch != NULL) && ((t % 10U) == 0U))
        {
            Sim_SendCrsfChannels(ch);
            /* 主循环在 1ms 节拍间隙也可能被多次调用，模拟实时解析 */
            Robot_Loop();
        }

        Sim_AdvanceMs(1U);
        Sim_PhysicsStep(0.001f);
        Robot_Loop();
    }
}

/* 检查 4 台 JM 电机是否全部处于关桥状态 */
static uint8_t Sim_AllBridgesDisabled(void)
{
    for (uint8_t id = 1U; id <= 4U; id++)
    {
        if (Sim_GetMotor(id)->bridge_enabled != 0U)
        {
            return 0U;
        }
    }
    return 1U;
}

/* 检查 4 台 JM 电机是否全部处于开桥出力状态 */
static uint8_t Sim_AllBridgesEnabled(void)
{
    for (uint8_t id = 1U; id <= 4U; id++)
    {
        if (Sim_GetMotor(id)->bridge_enabled == 0U)
        {
            return 0U;
        }
    }
    return 1U;
}

/* 获取指定节点号对应的逻辑轮速（rad/s，乘以安装方向后，推车逆时针为正） */
static float Sim_GetLogicalWheelRadS(uint8_t node_id)
{
    int8_t dir = -1;

    if (node_id == CHASSIS_FR_NODE_ID)
    {
        dir = CHASSIS_FR_DIRECTION;
    }
    else if (node_id == CHASSIS_FL_NODE_ID)
    {
        dir = CHASSIS_FL_DIRECTION;
    }
    else if (node_id == CHASSIS_BL_NODE_ID)
    {
        dir = CHASSIS_BL_DIRECTION;
    }
    else if (node_id == CHASSIS_BR_NODE_ID)
    {
        dir = CHASSIS_BR_DIRECTION;
    }

    return (float)dir * Sim_GetMotor(node_id)->velocity_rad_s;
}

/* 场景 1：上电初始化、过滤器配置、JM 上线与默认无力 */
static void Test_InitAndStartup(void)
{
    printf("[Case 1] Init, CAN filter & JM startup handshake\n");
    Sim_Reset();
    Robot_Init();

    EXPECT_TRUE(Sim_GetErrorHandlerCount() == 0U, "Robot_Init should not trigger Error_Handler");
    EXPECT_TRUE(Sim_IsCan1Started() == 1U, "CAN1 should be started");
    EXPECT_TRUE(Sim_GetCan1FilterBank() == 3U, "CAN1 JM filter bank should be 3");
    EXPECT_TRUE(Sim_GetCan1FilterId() == 0x300U, "CAN1 JM filter ID should be 0x300");
    EXPECT_TRUE(Sim_GetCan1FilterMask() == 0x700U, "CAN1 JM filter mask should be 0x700");

    /* 跑 30 ms，确认 4 台 JM 都完成首轮 GET_STATUS + DISABLE + GET_FEEDBACK */
    Sim_RunMs(30U, NULL, 0U);
    for (uint8_t id = 1U; id <= 4U; id++)
    {
        SimJmMotor_t *m = Sim_GetMotor(id);
        EXPECT_TRUE(m->status_req_count >= 1U, "JM should receive GET_STATUS on boot");
        EXPECT_TRUE(m->disable_frame_count >= 1U, "JM should receive DISABLE on boot");
        EXPECT_TRUE(m->feedback_req_count >= 1U, "JM should receive GET_FEEDBACK in RELAX");
        EXPECT_TRUE(m->iq_frame_count == 0U, "JM should not receive Iq without ELRS");
    }
    EXPECT_TRUE(Sim_AllBridgesDisabled() == 1U, "All motors should stay disabled without ELRS");
}

/* 场景 2：CRSF 帧解包、CRC 容错与 DMA 256B 环形绕回 */
static void Test_CrsfAndDmaWrap(void)
{
    uint16_t ch[16];
    uint8_t bad_frame[26];
    uint32_t valid_before;
    uint32_t crc_err_before;

    printf("[Case 2] CRSF parsing, CRC rejection & DMA ring buffer wrap\n");
    Sim_Reset();
    Robot_Init();

    Sim_InitDefaultChannels(ch);
    ch[0] = 200U;
    ch[1] = 1500U;
    ch[2] = 1811U;
    ch[3] = 172U;
    ch[4] = 172U;
    ch[15] = 1234U;

    /* 连续发 15 帧（15 * 26 = 390 字节 > 256 字节缓冲），强制触发 DMA 绕回 */
    valid_before = ELRS_CRSF_GetValidFrameCount();
    for (uint8_t k = 0U; k < 15U; k++)
    {
        Sim_SendCrsfChannels(ch);
        Robot_Loop();
    }
    EXPECT_TRUE((ELRS_CRSF_GetValidFrameCount() - valid_before) == 15U,
                "All 15 frames across DMA wrap should be decoded");
    EXPECT_TRUE(ELRS_CRSF_GetChannel(1U) == 200U, "CH1 raw value mismatch");
    EXPECT_TRUE(ELRS_CRSF_GetChannel(2U) == 1500U, "CH2 raw value mismatch");
    EXPECT_TRUE(ELRS_CRSF_GetChannel(3U) == 1811U, "CH3 raw value mismatch");
    EXPECT_TRUE(ELRS_CRSF_GetChannel(4U) == 172U, "CH4 raw value mismatch");
    EXPECT_TRUE(ELRS_CRSF_GetChannel(5U) == 172U, "CH5 raw value mismatch");
    EXPECT_TRUE(ELRS_CRSF_GetChannel(16U) == 1234U, "CH16 raw value mismatch");

    /* 注入一帧 CRC 损坏的报文，应被丢弃且错误计数加 1 */
    Sim_PackCrsfRcFrame(ch, bad_frame);
    bad_frame[25] ^= 0xFFU;
    crc_err_before = ELRS_CRSF_GetCrcErrorCount();
    valid_before = ELRS_CRSF_GetValidFrameCount();
    Sim_UART_InjectBytes(bad_frame, (uint16_t)sizeof(bad_frame));
    Robot_Loop();
    EXPECT_TRUE((ELRS_CRSF_GetCrcErrorCount() - crc_err_before) == 1U, "CRC error count should increment");
    EXPECT_TRUE(ELRS_CRSF_GetValidFrameCount() == valid_before, "Corrupted frame should not update valid count");
}

/* 场景 3：SA 拨杆锁定与摇杆死区 */
static void Test_SaLockAndDeadzone(void)
{
    uint16_t ch[16];
    float vx;
    float vy;
    float wz;

    printf("[Case 3] SA lock safety & stick deadzone\n");
    Sim_Reset();
    Robot_Init();
    Sim_RunMs(30U, NULL, 0U);

    /* SA 拨下（锁定）时推满三轴摇杆，4 台电机必须保持关桥 */
    Sim_InitDefaultChannels(ch);
    ch[ELRS_CH_ENABLE - 1U] = ELRS_CRSF_VALUE_MAX;
    ch[ELRS_CH_VX - 1U] = ELRS_CRSF_VALUE_MAX;
    ch[ELRS_CH_VY - 1U] = ELRS_CRSF_VALUE_MAX;
    ch[ELRS_CH_WZ - 1U] = ELRS_CRSF_VALUE_MAX;
    Sim_RunMs(200U, ch, 1U);
    EXPECT_TRUE(Sim_AllBridgesDisabled() == 1U, "Motors must stay disabled when SA is locked");

    /* SA 拨上（使能），摇杆偏移在死区内（±60 / 820 ≈ 0.073 < 0.08），车速应保持为 0 */
    ch[ELRS_CH_ENABLE - 1U] = ELRS_CRSF_VALUE_MIN;
    ch[ELRS_CH_VX - 1U] = (uint16_t)(ELRS_CRSF_VALUE_MID + 60U);
    ch[ELRS_CH_VY - 1U] = (uint16_t)(ELRS_CRSF_VALUE_MID - 60U);
    ch[ELRS_CH_WZ - 1U] = (uint16_t)(ELRS_CRSF_VALUE_MID + 50U);
    Sim_RunMs(300U, ch, 1U);
    EXPECT_TRUE(Sim_AllBridgesEnabled() == 1U, "Motors should enable when SA is up");
    Sim_ComputeBodyVelocity(&vx, &vy, &wz);
    EXPECT_NEAR(vx, 0.0f, 0.02f, "Deadzone vx should stay 0");
    EXPECT_NEAR(vy, 0.0f, 0.02f, "Deadzone vy should stay 0");
    EXPECT_NEAR(wz, 0.0f, 1.0f, "Deadzone wz should stay 0");
}

/* 场景 4：前进全链路仿真（含斜坡加速度与 4 轮 ID/方向核对） */
static void Test_ForwardAndRamp(void)
{
    uint16_t ch[16];
    float vx_early;
    float vx;
    float vy;
    float wz;
    float expected_rad_s = (0.70710678f * CHASSIS_VX_MAX_MPS) / CHASSIS_WHEEL_RADIUS_M;

    printf("[Case 4] Forward motion (CH3 up), ramp & wheel ID mapping\n");
    Sim_Reset();
    Robot_Init();
    Sim_RunMs(30U, NULL, 0U);

    Sim_InitDefaultChannels(ch);
    ch[ELRS_CH_ENABLE - 1U] = ELRS_CRSF_VALUE_MIN;
    ch[ELRS_CH_VX - 1U] = ELRS_CRSF_VALUE_MAX; /* CH3 上推满 -> 前进 +1.0 m/s */

    /* 运行 100 ms：斜坡 3.0 m/s^2 下目标速度约 0.30 m/s，实际速度应显著低于满速 1.0 m/s */
    Sim_RunMs(100U, ch, 1U);
    Sim_ComputeBodyVelocity(&vx_early, &vy, &wz);
    EXPECT_TRUE((vx_early > 0.05f) && (vx_early < 0.45f), "Ramp should limit early acceleration");

    /* 继续运行至 1400 ms 达到稳态 */
    Sim_RunMs(1300U, ch, 1U);
    Sim_ComputeBodyVelocity(&vx, &vy, &wz);
    EXPECT_NEAR(vx, CHASSIS_VX_MAX_MPS, 0.05f, "Steady forward vx should reach +1.0 m/s");
    EXPECT_NEAR(vy, 0.0f, 0.05f, "Steady forward vy should stay near 0");
    EXPECT_NEAR(wz, 0.0f, 2.0f, "Steady forward wz should stay near 0");

    /* 核对 4 个节点号（左上4、右上1、右下2、左下3）的逻辑轮速与物理方向负反馈 */
    EXPECT_NEAR(Sim_GetLogicalWheelRadS(1U), +expected_rad_s, 0.4f, "ID1(FR) logical speed on forward");
    EXPECT_NEAR(Sim_GetLogicalWheelRadS(2U), +expected_rad_s, 0.4f, "ID2(BR) logical speed on forward");
    EXPECT_NEAR(Sim_GetLogicalWheelRadS(3U), -expected_rad_s, 0.4f, "ID3(BL) logical speed on forward");
    EXPECT_NEAR(Sim_GetLogicalWheelRadS(4U), -expected_rad_s, 0.4f, "ID4(FL) logical speed on forward");

    /* direction = -1 时，物理速度必须与逻辑速度反号 */
    EXPECT_TRUE(Sim_GetMotor(1U)->velocity_rad_s < 0.0f, "ID1(FR) physical speed sign with dir=-1");
    EXPECT_TRUE(Sim_GetMotor(4U)->velocity_rad_s > 0.0f, "ID4(FL) physical speed sign with dir=-1");
}

/* 场景 5：横移全链路仿真（CH4 右推满 -> 向右移动 vy = -1.0 m/s） */
static void Test_StrafeRight(void)
{
    uint16_t ch[16];
    float vx;
    float vy;
    float wz;
    float expected_rad_s = (0.70710678f * CHASSIS_VY_MAX_MPS) / CHASSIS_WHEEL_RADIUS_M;

    printf("[Case 5] Strafe right (CH4 right -> vy = -1.0 m/s)\n");
    Sim_Reset();
    Robot_Init();
    Sim_RunMs(30U, NULL, 0U);

    Sim_InitDefaultChannels(ch);
    ch[ELRS_CH_ENABLE - 1U] = ELRS_CRSF_VALUE_MIN;
    ch[ELRS_CH_VY - 1U] = ELRS_CRSF_VALUE_MAX; /* CH4 右推满 -> 车体右移（vy < 0） */

    Sim_RunMs(1400U, ch, 1U);
    Sim_ComputeBodyVelocity(&vx, &vy, &wz);
    EXPECT_NEAR(vx, 0.0f, 0.05f, "Strafe right vx should stay near 0");
    EXPECT_NEAR(vy, -CHASSIS_VY_MAX_MPS, 0.05f, "Strafe right vy should reach -1.0 m/s");
    EXPECT_NEAR(wz, 0.0f, 2.0f, "Strafe right wz should stay near 0");

    /* 右移（vy < 0）：FR(45°)/FL(135°) 逻辑速度为负，BL(225°)/BR(315°) 为正 */
    EXPECT_NEAR(Sim_GetLogicalWheelRadS(1U), -expected_rad_s, 0.4f, "ID1(FR) logical speed on strafe right");
    EXPECT_NEAR(Sim_GetLogicalWheelRadS(2U), +expected_rad_s, 0.4f, "ID2(BR) logical speed on strafe right");
    EXPECT_NEAR(Sim_GetLogicalWheelRadS(3U), +expected_rad_s, 0.4f, "ID3(BL) logical speed on strafe right");
    EXPECT_NEAR(Sim_GetLogicalWheelRadS(4U), -expected_rad_s, 0.4f, "ID4(FL) logical speed on strafe right");
}

/* 场景 6：原地旋转（CH2 右推顺时针 / 左推逆时针） */
static void Test_Rotate(void)
{
    uint16_t ch[16];
    float vx;
    float vy;
    float wz;
    float expected_rad_s = (CHASSIS_ROTATE_RADIUS_M * CHASSIS_WZ_MAX_DPS * 0.0174532925f) / CHASSIS_WHEEL_RADIUS_M;

    printf("[Case 6] Rotate CW (CH2 right) & CCW (CH2 left)\n");
    Sim_Reset();
    Robot_Init();
    Sim_RunMs(30U, NULL, 0U);

    /* CH2 右推满 -> 顺时针旋转（wz = -180 deg/s） */
    Sim_InitDefaultChannels(ch);
    ch[ELRS_CH_ENABLE - 1U] = ELRS_CRSF_VALUE_MIN;
    ch[ELRS_CH_WZ - 1U] = ELRS_CRSF_VALUE_MAX;
    Sim_RunMs(1400U, ch, 1U);
    Sim_ComputeBodyVelocity(&vx, &vy, &wz);
    EXPECT_NEAR(vx, 0.0f, 0.05f, "CW rotate vx should be 0");
    EXPECT_NEAR(vy, 0.0f, 0.05f, "CW rotate vy should be 0");
    EXPECT_NEAR(wz, -CHASSIS_WZ_MAX_DPS, 6.0f, "CW rotate wz should reach -180 deg/s");
    for (uint8_t id = 1U; id <= 4U; id++)
    {
        EXPECT_NEAR(Sim_GetLogicalWheelRadS(id), -expected_rad_s, 0.4f, "All 4 wheels CW logical speed");
    }

    /* CH2 左推满 -> 逆时针旋转（wz = +180 deg/s） */
    ch[ELRS_CH_WZ - 1U] = ELRS_CRSF_VALUE_MIN;
    Sim_RunMs(1800U, ch, 1U);
    Sim_ComputeBodyVelocity(&vx, &vy, &wz);
    EXPECT_NEAR(wz, +CHASSIS_WZ_MAX_DPS, 6.0f, "CCW rotate wz should reach +180 deg/s");
    for (uint8_t id = 1U; id <= 4U; id++)
    {
        EXPECT_NEAR(Sim_GetLogicalWheelRadS(id), +expected_rad_s, 0.4f, "All 4 wheels CCW logical speed");
    }
}

/* 场景 7：复合运动超速等比例限幅（保持方向不偏且不超过轮速上限） */
static void Test_CombinedOverspeedScale(void)
{
    uint16_t ch[16];
    float vx;
    float vy;
    float wz;
    float max_wheel = 0.0f;

    printf("[Case 7] Combined translation + rotation overspeed scaling\n");
    Sim_Reset();
    Robot_Init();
    Sim_RunMs(30U, NULL, 0U);

    /* 同时前推 CH3、左推 CH4（vy=+1）、左推 CH2（wz=+180）：
     * FR(45°) 理论轮速 = (0.707*1 + 0.707*1 + 0.20*3.1416) / 0.076 ≈ 26.88 rad/s > 15 rad/s */
    Sim_InitDefaultChannels(ch);
    ch[ELRS_CH_ENABLE - 1U] = ELRS_CRSF_VALUE_MIN;
    ch[ELRS_CH_VX - 1U] = ELRS_CRSF_VALUE_MAX;
    ch[ELRS_CH_VY - 1U] = ELRS_CRSF_VALUE_MIN;
    ch[ELRS_CH_WZ - 1U] = ELRS_CRSF_VALUE_MIN;

    Sim_RunMs(1800U, ch, 1U);
    Sim_ComputeBodyVelocity(&vx, &vy, &wz);

    for (uint8_t id = 1U; id <= 4U; id++)
    {
        float w = fabsf(Sim_GetLogicalWheelRadS(id));
        if (w > max_wheel)
        {
            max_wheel = w;
        }
    }

    EXPECT_TRUE(max_wheel <= (CHASSIS_WHEEL_MAX_RAD_S + 0.5f), "Max wheel speed must respect limit");
    EXPECT_NEAR(max_wheel, CHASSIS_WHEEL_MAX_RAD_S, 0.8f, "Fastest wheel should saturate near max limit");
    /* 等比例缩小时 vx 与 vy 仍应相等（45° 方向不变） */
    EXPECT_NEAR(vx, vy, 0.06f, "Diagonal direction vx == vy should be preserved under scaling");
    EXPECT_TRUE(wz > 60.0f, "Rotation component should be preserved under scaling");
}

/* 场景 8：ELRS 断链超时保护与串口出错自动重启 */
static void Test_ElrsTimeoutAndUartRecovery(void)
{
    uint16_t ch[16];
    uint32_t restart_before;

    printf("[Case 8] ELRS timeout protection & UART error recovery\n");
    Sim_Reset();
    Robot_Init();
    Sim_RunMs(30U, NULL, 0U);

    Sim_InitDefaultChannels(ch);
    ch[ELRS_CH_ENABLE - 1U] = ELRS_CRSF_VALUE_MIN;
    ch[ELRS_CH_VX - 1U] = ELRS_CRSF_VALUE_MAX;
    Sim_RunMs(300U, ch, 1U);
    EXPECT_TRUE(Sim_AllBridgesEnabled() == 1U, "Motors should be active before link loss");

    /* 停止发 CRSF 帧，经过超过 200 ms（给 250 ms）后应自动关桥 */
    Sim_RunMs(250U, NULL, 0U);
    EXPECT_TRUE(Sim_AllBridgesDisabled() == 1U, "Motors must disable after ELRS timeout");

    /* 重新恢复发帧，底盘应能重新使能 */
    Sim_RunMs(100U, ch, 1U);
    EXPECT_TRUE(Sim_AllBridgesEnabled() == 1U, "Motors should recover when ELRS link returns");

    /* 模拟 USART1 出错回调，主循环应自动重启 DMA 并恢复通信 */
    restart_before = Sim_GetUartRestartCount();
    Sim_UART_TriggerError();
    Sim_RunMs(50U, ch, 1U);
    EXPECT_TRUE((Sim_GetUartRestartCount() - restart_before) == 1U, "UART DMA should auto-restart on error");
    EXPECT_TRUE(ELRS_CRSF_IsOnline(HAL_GetTick()) == 1U, "ELRS should be online again after UART recovery");
}

/* 场景 9：单台 JM 掉线 / 故障锁存，必须 SA 拨回锁定解除，以及电流限幅校验 */
static void Test_MotorOfflineFaultLatchAndCurrentLimit(void)
{
    uint16_t ch[16];

    printf("[Case 9] JM offline/fault latch, SA reset & current limit check\n");
    Sim_Reset();
    Robot_Init();
    Sim_RunMs(30U, NULL, 0U);

    Sim_InitDefaultChannels(ch);
    ch[ELRS_CH_ENABLE - 1U] = ELRS_CRSF_VALUE_MIN;
    ch[ELRS_CH_VX - 1U] = ELRS_CRSF_VALUE_MAX;
    Sim_RunMs(300U, ch, 1U);
    EXPECT_TRUE(Sim_AllBridgesEnabled() == 1U, "Motors should be driving before fault");

    /* 模拟 ID3 断电掉线 130 ms（> 100 ms 离线阈值），其余 3 台必须全部关桥 */
    Sim_GetMotor(3U)->online = 0U;
    Sim_GetMotor(3U)->bridge_enabled = 0U;
    Sim_GetMotor(3U)->iq_cmd_a = 0.0f;
    Sim_RunMs(130U, ch, 1U);
    EXPECT_TRUE(Sim_GetMotor(1U)->bridge_enabled == 0U, "ID1 must disable on ID3 offline");
    EXPECT_TRUE(Sim_GetMotor(2U)->bridge_enabled == 0U, "ID2 must disable on ID3 offline");
    EXPECT_TRUE(Sim_GetMotor(4U)->bridge_enabled == 0U, "ID4 must disable on ID3 offline");

    /* ID3 重新上电恢复在线但 SA 依然在使能位：故障锁存生效，不可自动起步，且不得下发新的 Iq 帧 */
    {
        uint32_t iq_cnt_before[4];

        for (uint8_t id = 1U; id <= 4U; id++)
        {
            iq_cnt_before[id - 1U] = Sim_GetMotor(id)->iq_frame_count;
        }
        Sim_GetMotor(3U)->online = 1U;
        Sim_RunMs(150U, ch, 1U);
        EXPECT_TRUE(Sim_AllBridgesDisabled() == 1U, "Fault latch must keep motors disabled until SA locks");
        for (uint8_t id = 1U; id <= 4U; id++)
        {
            EXPECT_TRUE(Sim_GetMotor(id)->iq_frame_count == iq_cnt_before[id - 1U],
                        "No Iq frames may be sent while fault latch is active");
        }
    }

    /* SA 拨回锁定清锁存，再重新拨上使能：恢复驱动 */
    ch[ELRS_CH_ENABLE - 1U] = ELRS_CRSF_VALUE_MAX;
    Sim_RunMs(30U, ch, 1U);
    ch[ELRS_CH_ENABLE - 1U] = ELRS_CRSF_VALUE_MIN;
    Sim_RunMs(100U, ch, 1U);
    EXPECT_TRUE(Sim_AllBridgesEnabled() == 1U, "Motors should resume after SA lock->enable reset");

    /* 模拟 ID2 上报过流故障（0x380 fault = 0x0002），最晚 100 ms 问状态后触发关桥 */
    Sim_GetMotor(2U)->fault = 0x0002U;
    Sim_RunMs(130U, ch, 1U);
    EXPECT_TRUE(Sim_AllBridgesDisabled() == 1U, "All motors must disable when any JM reports fault");

    /* 检查 4 台电机全程收到的最大电流绝对值都不超过限流 CHASSIS_CURRENT_LIMIT_A */
    for (uint8_t id = 1U; id <= 4U; id++)
    {
        EXPECT_TRUE(Sim_GetMotor(id)->max_abs_iq_seen_a <= (CHASSIS_CURRENT_LIMIT_A + 0.002f),
                    "Sent Iq current must never exceed CHASSIS_CURRENT_LIMIT_A");
    }
}

int main(void)
{
    printf("=== JM_C_ELRS Host Full-Chain Simulation ===\n");

    Test_InitAndStartup();
    Test_CrsfAndDmaWrap();
    Test_SaLockAndDeadzone();
    Test_ForwardAndRamp();
    Test_StrafeRight();
    Test_Rotate();
    Test_CombinedOverspeedScale();
    Test_ElrsTimeoutAndUartRecovery();
    Test_MotorOfflineFaultLatchAndCurrentLimit();

    printf("=== Result: %d passed, %d failed ===\n", g_pass_count, g_fail_count);
    return (g_fail_count == 0) ? 0 : 1;
}
