/*
 * 功率计，挂在底盘 CAN1 上旁听：INA228 每转完一个窗口给一个 ALERT 脉冲，把这个窗口的母线功率和四个轮子的
 * Iq 指令、转速打成一帧发出去（帧格式见 meter_config.h），给电脑拟合底盘功率模型。本机不控制任何电机。
 */
#include "robot.h"

#include "can.h"
#include "can_bus.h"
#include "i2c.h"
#include "ina228.h"
#include "main.h"
#include "meter_config.h"

typedef struct
{
    float iq_a;             /* 最近一次 Iq 指令，电机自己的方向 */
    uint8_t commanded;      /* 1：收到了指令，还没等到它的回帧 */
    uint8_t replies;        /* 本窗口累加了几对“指令 + 回帧” */
    float sum_iw;           /* 本窗口 Σ I·ω。I、ω 是同一个正方向，乘积和方向定义无关 */
    float sum_ii;           /* 本窗口 Σ I² */
    float sum_w;            /* 本窗口 Σ |ω| */
} MeterWheel_t;

static MeterWheel_t meter_wheels[METER_WHEEL_COUNT];    /* 下标 = 节点号 - 1，CAN 接收中断里累加 */
static volatile uint8_t meter_window_done;              /* ALERT 中断置 1 */
static uint32_t meter_window_tick;                      /* 最近一次窗口结束或配置 INA228 的时刻 */
static uint32_t meter_window_count;                     /* 读成功的窗口数 */
static float meter_voltage_v;
static float meter_current_a;

/* 取走本窗口的累加值并清零。最近的指令留着，它的回帧可能落在下一个窗口 */
static void Meter_TakeWindow(MeterWheel_t window[METER_WHEEL_COUNT])
{
    __disable_irq();
    for (uint8_t i = 0U; i < METER_WHEEL_COUNT; i++)
    {
        window[i] = meter_wheels[i];
        meter_wheels[i].replies = 0U;
        meter_wheels[i].sum_iw = 0.0f;
        meter_wheels[i].sum_ii = 0.0f;
        meter_wheels[i].sum_w = 0.0f;
    }
    __enable_irq();
}

/* 配置 INA228：它从这里重新开始转换，轮子也从这里开始累加 */
static void Meter_Restart(void)
{
    MeterWheel_t discarded[METER_WHEEL_COUNT];

    (void)INA228_Init(&hi2c1);      /* 没成功的话收不到 ALERT，超时后再来一次 */
    Meter_TakeWindow(discarded);
    meter_window_tick = HAL_GetTick();
}

/* 按分辨率换成整数（四舍五入，超出范围取边界），高字节在前写两个字节 */
static void Meter_Put16(uint8_t *data, float value, float lsb, float min, float max)
{
    float steps = value / lsb;
    int32_t raw;

    if (steps > max)
    {
        steps = max;
    }
    else if (steps < min)
    {
        steps = min;
    }
    raw = (int32_t)(steps + ((steps >= 0.0f) ? 0.5f : -0.5f));
    data[0] = (uint8_t)((uint32_t)raw >> 8);
    data[1] = (uint8_t)raw;
}

static void Meter_EndWindow(void)
{
    MeterWheel_t window[METER_WHEEL_COUNT];
    uint8_t data[8];
    uint8_t length = 2U;
    float sum_iw = 0.0f;
    float sum_ii = 0.0f;
    float sum_w = 0.0f;
    uint8_t i;

    Meter_TakeWindow(window);
    if (INA228_Read(&hi2c1, &meter_voltage_v, &meter_current_a) != HAL_OK)
    {
        return;
    }
    Meter_Put16(&data[0], meter_voltage_v * meter_current_a, METER_POWER_LSB_W, -32768.0f, 32767.0f);

    /* 四个轮子都全程在出力才带上轮子的量，循环停在第一个不够数的轮子上 */
    for (i = 0U; (i < METER_WHEEL_COUNT) && (window[i].replies >= METER_WHEEL_MIN_REPLIES); i++)
    {
        sum_iw += window[i].sum_iw / (float)window[i].replies;
        sum_ii += window[i].sum_ii / (float)window[i].replies;
        sum_w += window[i].sum_w / (float)window[i].replies;
    }
    if (i == METER_WHEEL_COUNT)
    {
        Meter_Put16(&data[2], sum_iw, METER_SUM_IW_LSB, -32768.0f, 32767.0f);
        Meter_Put16(&data[4], sum_ii, METER_SUM_II_LSB, 0.0f, 65535.0f);
        Meter_Put16(&data[6], sum_w, METER_SUM_W_LSB, 0.0f, 65535.0f);
        length = 8U;
    }
    (void)CAN_Bus_SendStdData(&hcan, METER_CAN_ID, data, length);   /* 发不出去就丢掉这个窗口 */

    meter_window_count++;
    if ((meter_window_count % METER_LED_TOGGLE_WINDOWS) == 0U)
    {
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    }
}

void Robot_Init(void)
{
    static const uint16_t feedback_ids[4] = {METER_JM_FEEDBACK_ID + 1U, METER_JM_FEEDBACK_ID + 2U,
                                             METER_JM_FEEDBACK_ID + 3U, METER_JM_FEEDBACK_ID + 4U};
    static const uint16_t iq_ids[4] = {METER_JM_IQ_ID + 1U, METER_JM_IQ_ID + 2U,
                                       METER_JM_IQ_ID + 3U, METER_JM_IQ_ID + 4U};

    if ((CAN_Bus_ConfigStdIdList(&hcan, 0U, 14U, feedback_ids) != HAL_OK) ||
        (CAN_Bus_ConfigStdIdList(&hcan, 1U, 14U, iq_ids) != HAL_OK) ||
        (CAN_Bus_StartRxFifo0(&hcan) != HAL_OK))
    {
        Error_Handler();
    }
    Meter_Restart();
}

void Robot_Loop(void)
{
    if (meter_window_done != 0U)
    {
        meter_window_done = 0U;
        meter_window_tick = HAL_GetTick();
        Meter_EndWindow();
    }
    else if ((HAL_GetTick() - meter_window_tick) >= METER_ALERT_TIMEOUT_MS)
    {
        Meter_Restart();            /* INA228 没配上，或者掉过电丢了配置 */
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    if (pin == INA_ALERT_Pin)
    {
        meter_window_done = 1U;
    }
}

/* 过滤器只放进四个轮子的回帧和指令。一对是：F405 发指令，电机马上回一帧 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can)
{
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];
    MeterWheel_t *wheel;

    if ((CAN_Bus_ReadFifo0(can, &header, data) != HAL_OK) || (header.DLC != 8U))
    {
        return;
    }
    wheel = &meter_wheels[(header.StdId & 0x3FU) - 1U];

    if (header.StdId > METER_JM_IQ_ID)
    {
        wheel->iq_a = (float)(int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8)) * 0.001f;
        wheel->commanded = 1U;
    }
    else if (wheel->commanded != 0U)    /* 不出力时的回帧前面没有指令，不算 */
    {
        float speed = (float)(int16_t)((uint16_t)data[4] | ((uint16_t)data[5] << 8)) * 0.1f;

        wheel->commanded = 0U;
        wheel->replies++;
        wheel->sum_iw += wheel->iq_a * speed;
        wheel->sum_ii += wheel->iq_a * wheel->iq_a;
        wheel->sum_w += (speed >= 0.0f) ? speed : -speed;
    }
}
