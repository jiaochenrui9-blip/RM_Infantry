#include "ins.h"

#include <math.h>
#include <string.h>

#include "ins_config.h"
#include "BMI088.h"

#define INS_CALIBRATE_SAMPLES    5000U     /* 连续这么多个静止样本（约 5 s）用来标定零偏，期间动了就重来 */
#define INS_SAMPLE_TIMEOUT_MS    10U       /* 超过这么久没有新样本，valid 置 0 */

static const float ins_up_axis[3] = INS_UP_AXIS;

/* 调试器里 watch 这几个变量 */
static uint8_t ins_init_status = BMI088_ERR_NOT_INIT;   /* INS_Init 的返回值（BMI088_Status_t），0 为成功 */
static uint32_t ins_calibrate_count;    /* 已用于标定的样本数，到 INS_CALIBRATE_SAMPLES 为止；车在动时一直回到 0 */
static uint32_t ins_last_tick;          /* 最后一次处理样本的 tick，正常时每毫秒跟着变 */
static float ins_gyro_sum[3];           /* 标定用的累加和，都在板子坐标系 */
static float ins_acc_sum[3];
static float ins_gyro_offset[3];        /* 陀螺仪零偏（板子坐标系，°/s），标定完才有，之后每个样本先减它 */
static InsFeedback_t ins_feedback;

/* 从头标定：计数和两个累加和一起清 */
static void INS_RestartCalibration(void)
{
    ins_calibrate_count = 0U;
    memset(ins_gyro_sum, 0, sizeof(ins_gyro_sum));
    memset(ins_acc_sum, 0, sizeof(ins_acc_sum));
}

/* 标定期间判断动没动：角速度、加速度的每个轴都和已累加样本的均值比，有一个超出阈值就算动了。
   不能和 0 比：原始角速度带着零偏，加速度带着重力。整车绕竖直轴匀速慢转，两项都看不出来 */
static uint8_t INS_IsStill(const BMI088_Data_t *sample)
{
    const float n = (float)ins_calibrate_count;
    uint8_t i;

    /* 第一个样本当基准，还没有均值可比 */
    if (ins_calibrate_count == 0U)
    {
        return 1U;
    }
    for (i = 0U; i < 3U; i++)
    {
        if ((fabsf(sample->gyro_dps[i] - ins_gyro_sum[i] / n) > INS_GYRO_STILL_THRESHOLD_DPS) ||
            (fabsf(sample->acc_g[i] - ins_acc_sum[i] / n) > INS_ACC_STILL_THRESHOLD_G))
        {
            return 0U;
        }
    }
    return 1U;
}

/* 标定：静止时角速度的平均就是零偏。加速度只用来判断动没动 */
static void INS_Calibrate(const BMI088_Data_t *sample)
{
    uint8_t i;

    for (i = 0U; i < 3U; i++)
    {
        ins_gyro_sum[i] += sample->gyro_dps[i];
        ins_acc_sum[i] += sample->acc_g[i];
    }
    ins_calibrate_count++;
    if (ins_calibrate_count >= INS_CALIBRATE_SAMPLES)
    {
        for (i = 0U; i < 3U; i++)
        {
            ins_gyro_offset[i] = ins_gyro_sum[i] / (float)INS_CALIBRATE_SAMPLES;
        }
    }
}

uint8_t INS_Init(SPI_HandleTypeDef *hspi)
{
    INS_RestartCalibration();
    ins_last_tick = 0U;
    memset(&ins_feedback, 0, sizeof(ins_feedback));

    ins_init_status = BMI088_Init(hspi);
    return ins_init_status;
}

void INS_Update(uint32_t now_tick)
{
    BMI088_Data_t sample;
    float rate_dps;
    uint8_t i;

    /* 初始化失败：valid 一直为 0。不在这里重试，BMI088_Init 里的延时共约 85 ms，会卡住控制 */
    if (ins_init_status != BMI088_OK)
    {
        return;
    }

    /* 1. 上一周期启动的 DMA 读完了：取样本（板子坐标系，没减零偏） */
    if (BMI088_GetSample(&sample) != 0U)
    {
        ins_last_tick = now_tick;

        if (ins_calibrate_count >= INS_CALIBRATE_SAMPLES)
        {
            rate_dps = 0.0f;
            for (i = 0U; i < 3U; i++)
            {
                rate_dps += ins_up_axis[i] * (sample.gyro_dps[i] - ins_gyro_offset[i]);
            }
            ins_feedback.yaw_rate_dps = rate_dps;
        }
        else if (INS_IsStill(&sample) != 0U)
        {
            INS_Calibrate(&sample);
        }
        else
        {
            INS_RestartCalibration();
        }
    }

    /* 2. 不管这周期有没有样本都启动下一次。SPI / DMA 出错后驱动回到空闲，这里接着启动 */
    (void)BMI088_StartSample();

    /* 3. 每周期重算 valid：标定完、且最近 10 ms 内有新样本，采样恢复后自动回到 1，怎么处理交给用它的模块 */
    ins_feedback.valid = ((ins_calibrate_count >= INS_CALIBRATE_SAMPLES) &&
                          ((now_tick - ins_last_tick) <= INS_SAMPLE_TIMEOUT_MS)) ? 1U : 0U;
}

void INS_GetFeedback(InsFeedback_t *feedback)
{
    if (feedback != NULL)
    {
        *feedback = ins_feedback;
    }
}
