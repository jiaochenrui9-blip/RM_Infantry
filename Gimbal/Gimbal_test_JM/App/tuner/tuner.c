#include "tuner.h"

#include <math.h>
#include <string.h>

#include "pc_link.h"
#include "pc_link_dma.h"
#include "pc_link_usb.h"
#include "user_math.h"

/* 上位机 100 ms 发一次心跳，连丢 5 个算断开 */
#define TUNER_PC_TIMEOUT_MS         500U

/* 下面两个按控制周期数，一个周期约 1 ms */
#define TUNER_WAVE_PERIOD           2U      /* 隔几个周期采一个波形点，2 是 500 Hz、每秒 100 帧。ESP32 那路在 RSSI −80 dBm 上下时空口
                                               发不完这么多：实测丢 9%~25%，心跳、应答也跟着堵在车端，那种场合改成 4 */
#define TUNER_REPORT_PERIOD         5U      /* 读全部参数时隔几个周期发一个：ESP32 一个参数发一个空口包，一口气发它排不下 */

#define TUNER_EXCITE_MAX_HZ         50.0f
#define TUNER_EXCITE_MAX_MS         60000U

/* 软限位的参数 ID，发激励前用它查会不会走出去 */
#define TUNER_ID_YAW_MIN_DEG        0x010CU
#define TUNER_ID_YAW_MAX_DEG        0x010DU
#define TUNER_ID_PITCH_MIN_DEG      0x020AU
#define TUNER_ID_PITCH_MAX_DEG      0x020BU

#define TUNER_PI                    3.14159265f

/* 轴的编号，协议里的波形组、激励对象也是这么编的 */
#define TUNER_YAW                   0U
#define TUNER_PITCH                 1U
#define TUNER_AXIS_COUNT            2U

#define TUNER_GROUP_IMU             4U      /* IMU 的波形组。协议里 2、3 是底盘、发射，本板没接 */

static uint32_t tuner_cycle;                    /* 控制周期计数。波形抽点、激励计时按它，不按 HAL tick：
                                                   控制跟着陀螺仪跑，tick 偶尔走 0 或 2，正弦会一顿一顿 */

static GimbalMode_e tuner_mode;                 /* 使能的模式，RELAX 就是没使能 */
static float tuner_hold_deg[TUNER_AXIS_COUNT];  /* 停住的角，在 tuner_mode 的坐标系里 */
static uint8_t tuner_spin;                      /* 小陀螺开着 */

static PcLink_StepTest_t tuner_excite;          /* 正在发的激励，type 是 STOP 就是没有 */
static uint32_t tuner_excite_start;             /* 开始时的 tuner_cycle */

static uint8_t tuner_wave_on;
static PcLink_WaveBatch_t tuner_wave;           /* 正在攒的一帧，samples 是已经攒了几个 */

static uint8_t tuner_report_on;                 /* 正在逐个发全部参数 */
static uint8_t tuner_report_index;              /* 下一个发第几个 */
static uint8_t tuner_report_seq;                /* 请求帧的 seq，发完回 ACK 用 */

/* ---- 发 ---- */

static void Tuner_Send(uint16_t cmd, const void *data, uint16_t len)
{
    uint8_t frame[PC_LINK_MAX_DATA_LEN + PC_LINK_OVERHEAD];
    uint16_t frame_len = PcLink_Pack(frame, sizeof(frame), cmd, data, len);

    /* 两条路都发。发送缓冲满了就丢：参数、应答上位机等不到会重发，波形它按时间戳能看出丢了几帧 */
    (void)PcLink_DMA_Send(frame, frame_len);
    PcLink_USB_Send(frame, frame_len);
}

static void Tuner_SendAck(uint16_t cmd, uint8_t seq, uint8_t result)
{
    PcLink_Ack_t ack = {cmd, seq, result};

    Tuner_Send(PC_LINK_CMD_ACK, &ack, sizeof(ack));
}

static void Tuner_SendParam(uint16_t id, float value, uint8_t status)
{
    PcLink_ParamValue_t param = {id, value, status};

    Tuner_Send(PC_LINK_CMD_PARAM_VALUE, &param, sizeof(param));
}

/* ---- 参数 ---- */

/* 按 ID 找参数，返回它是第几个，value 给出现在的值；没有返回 -1，value 是 0 */
static int16_t Tuner_FindParam(uint16_t id, float *value)
{
    uint16_t param_id;

    for (uint8_t i = 0U; Gimbal_GetParam(i, &param_id, value) != 0U; i++)
    {
        if (param_id == id)
        {
            return (int16_t)i;
        }
    }
    *value = 0.0f;
    return -1;
}

/* 写一个参数。不管成没成都回读一次再发给上位机，它显示的总是车上真正在用的值 */
static void Tuner_WriteParam(const PcLink_ParamSet_t *request)
{
    float value;
    int16_t index = Tuner_FindParam(request->id, &value);
    uint8_t result = PC_LINK_RESULT_UNKNOWN;

    if (index >= 0)
    {
        switch (Gimbal_SetParam((uint8_t)index, request->value))
        {
        case HAL_OK:
            result = PC_LINK_RESULT_OK;
            break;
        case HAL_BUSY:
            result = PC_LINK_RESULT_READONLY;
            break;
        default:
            result = PC_LINK_RESULT_OUT_OF_RANGE;
            break;
        }
        (void)Tuner_FindParam(request->id, &value);
    }
    Tuner_SendParam(request->id, value, result);
}

/* 读全部参数的那一轮：每次发一个，发完了回 ACK */
static void Tuner_ReportNext(void)
{
    uint16_t id;
    float value;

    if (Gimbal_GetParam(tuner_report_index, &id, &value) != 0U)
    {
        Tuner_SendParam(id, value, PC_LINK_RESULT_OK);
        tuner_report_index++;
    }
    else
    {
        Tuner_SendAck(PC_LINK_CMD_PARAM_GET, tuner_report_seq, PC_LINK_RESULT_OK);
        tuner_report_on = 0U;
    }
}

/* ---- 使能 ---- */

/* 现在能不能在 mode 下闭环。使能时查一次，使能着的每个周期也查，不满足就退回无力。
   电机、IMU 这两条和 gimbal.c 的 Gimbal_UpdateMode 一样：它遇到会锁住故障，指令给一次无力才解，这里一退出就给了 */
static uint8_t Tuner_CheckMode(GimbalMode_e mode, const InsFeedback_t *imu, const GimbalFeedback_t *gimbal_fb)
{
    PcLink_RobotCmd_t robot_cmd;

    if ((PcLink_IsEstop() != 0U) || (PcLink_GetRobotCmd(&robot_cmd) != 0U))
    {
        return PC_LINK_RESULT_READONLY;
    }
    if ((gimbal_fb->online == 0U) || ((mode == GIMBAL_MODE_IMU) && (imu->valid == 0U)))
    {
        return PC_LINK_RESULT_ERROR;
    }
    return PC_LINK_RESULT_OK;
}

/* yaw 在 mode 坐标系里的角比编码器角多出来多少。IMU 模式用对地角，编码器模式就是编码器角。pitch 两个模式都是编码器角 */
static float Tuner_YawOffset(GimbalMode_e mode, const GimbalFeedback_t *gimbal_fb)
{
    return (mode == GIMBAL_MODE_IMU) ? Math_WrapDeg180(gimbal_fb->yaw_imu_deg - gimbal_fb->yaw_rel_deg) : 0.0f;
}

static void Tuner_GetLimit(uint8_t axis, float *min_deg, float *max_deg)
{
    (void)Tuner_FindParam((axis == TUNER_YAW) ? TUNER_ID_YAW_MIN_DEG : TUNER_ID_PITCH_MIN_DEG, min_deg);
    (void)Tuner_FindParam((axis == TUNER_YAW) ? TUNER_ID_YAW_MAX_DEG : TUNER_ID_PITCH_MAX_DEG, max_deg);
}

static uint8_t Tuner_SetMode(uint8_t request, const InsFeedback_t *imu, const GimbalFeedback_t *gimbal_fb)
{
    GimbalMode_e mode;
    uint8_t result;
    float min_deg;
    float max_deg;

    if (request > (uint8_t)GIMBAL_MODE_IMU)
    {
        return PC_LINK_RESULT_OUT_OF_RANGE;
    }
    mode = (GimbalMode_e)request;
    if (mode == tuner_mode)
    {
        return PC_LINK_RESULT_OK;   /* 应答丢了上位机会重发，停住的角不能跟着重取 */
    }
    if (mode != GIMBAL_MODE_RELAX)
    {
        result = Tuner_CheckMode(mode, imu, gimbal_fb);
        if (result != PC_LINK_RESULT_OK)
        {
            return result;
        }
        /* 停在现在的角上。无力时炮管会垂到软限位外面，这时停在限位上，后面的激励才走得出要的幅值 */
        Tuner_GetLimit(TUNER_YAW, &min_deg, &max_deg);
        tuner_hold_deg[TUNER_YAW] = Math_WrapDeg180(Math_Clamp(gimbal_fb->yaw_rel_deg, min_deg, max_deg) +
                                                    Tuner_YawOffset(mode, gimbal_fb));
        Tuner_GetLimit(TUNER_PITCH, &min_deg, &max_deg);
        tuner_hold_deg[TUNER_PITCH] = Math_Clamp(gimbal_fb->pitch_rel_deg, min_deg, max_deg);
    }
    tuner_excite.type = PC_LINK_EXCITE_STOP;
    tuner_spin = 0U;
    tuner_mode = mode;
    return PC_LINK_RESULT_OK;
}

/* 开、停小陀螺。底盘转的时候枪口要靠 IMU 对地稳住，编码器模式下会跟着底盘一起甩，所以只有 IMU 模式能开；停随时都行 */
static uint8_t Tuner_SetSpin(uint8_t request)
{
    if (request > 1U)
    {
        return PC_LINK_RESULT_OUT_OF_RANGE;
    }
    if ((request != 0U) && (tuner_mode != GIMBAL_MODE_IMU))
    {
        return PC_LINK_RESULT_READONLY;
    }
    tuner_spin = request;
    return PC_LINK_RESULT_OK;
}

/* ---- 激励 ---- */

static uint8_t Tuner_StartExcite(const PcLink_StepTest_t *request, const GimbalFeedback_t *gimbal_fb)
{
    float min_deg;
    float max_deg;
    float hold_deg;

    if (request->type == PC_LINK_EXCITE_STOP)
    {
        tuner_excite.type = PC_LINK_EXCITE_STOP;
        return PC_LINK_RESULT_OK;
    }
    if (request->axis >= TUNER_AXIS_COUNT)
    {
        return PC_LINK_RESULT_UNKNOWN;
    }
    if (tuner_mode == GIMBAL_MODE_RELAX)
    {
        return PC_LINK_RESULT_READONLY;
    }

    /* 写成“在范围内”再取反，NaN 也挡得住。幅值超过 180° 时不限位的 yaw 会从另一边绕过去 */
    if ((request->type > PC_LINK_EXCITE_SINE) || (request->duration_ms > TUNER_EXCITE_MAX_MS) ||
        !(fabsf(request->amplitude) <= 180.0f) ||
        ((request->type != PC_LINK_EXCITE_STEP) &&
         !((request->freq_hz > 0.0f) && (request->freq_hz <= TUNER_EXCITE_MAX_HZ))))
    {
        return PC_LINK_RESULT_OUT_OF_RANGE;
    }

    /* 走到的最远处要在软限位里：gimbal.c 会把目标截在限位上，不会撞，但测出来的就不是要的阶跃了。
       限位是编码器角，停住的角先换过去；方波、正弦往两边走，两头都查 */
    Tuner_GetLimit(request->axis, &min_deg, &max_deg);
    hold_deg = tuner_hold_deg[request->axis];
    if (request->axis == TUNER_YAW)
    {
        hold_deg = Math_WrapDeg180(hold_deg - Tuner_YawOffset(tuner_mode, gimbal_fb));
    }
    if (((max_deg - min_deg) < 360.0f) &&
        ((hold_deg + request->amplitude < min_deg) || (hold_deg + request->amplitude > max_deg) ||
         ((request->type != PC_LINK_EXCITE_STEP) &&
          ((hold_deg - request->amplitude < min_deg) || (hold_deg - request->amplitude > max_deg)))))
    {
        return PC_LINK_RESULT_OUT_OF_RANGE;
    }

    tuner_excite = *request;
    tuner_excite_start = tuner_cycle;
    return PC_LINK_RESULT_OK;
}

/* 激励这个周期比停住的角多出多少度。到时间就结束，回到停住的角 */
static float Tuner_ExciteOffset(void)
{
    uint32_t elapsed = tuner_cycle - tuner_excite_start;    /* 周期数，约等于 ms */
    float phase;

    if (elapsed >= tuner_excite.duration_ms)
    {
        tuner_excite.type = PC_LINK_EXCITE_STOP;
    }

    phase = fmodf((float)elapsed * 0.001f * tuner_excite.freq_hz, 1.0f);    /* 一个周期里走到哪，0~1 */
    switch (tuner_excite.type)
    {
    case PC_LINK_EXCITE_STEP:
        return tuner_excite.amplitude;
    case PC_LINK_EXCITE_SQUARE:
        return (phase < 0.5f) ? tuner_excite.amplitude : -tuner_excite.amplitude;
    case PC_LINK_EXCITE_SINE:
        return tuner_excite.amplitude * sinf(2.0f * TUNER_PI * phase);
    default:
        return 0.0f;
    }
}

/* ---- 波形 ---- */

static uint8_t Tuner_StartWave(uint8_t group)
{
    if ((group >= TUNER_AXIS_COUNT) && (group != TUNER_GROUP_IMU))
    {
        return PC_LINK_RESULT_UNKNOWN;
    }
    tuner_wave.group = group;
    tuner_wave.channels = PC_LINK_WAVE_CHANNELS;
    tuner_wave.samples = 0U;                    /* 换组时攒了一半的不要了 */
    tuner_wave.period_ms = TUNER_WAVE_PERIOD;
    tuner_wave_on = 1U;
    return PC_LINK_RESULT_OK;
}

/* IMU 那一组：0 IMU 的 yaw  1 编码器的 yaw  2 车头的对地角（前两个相减）  3 IMU 的 pitch  4 编码器的 pitch（°）
   5、6 yaw、pitch 角速度（°/s）  7 BMI088 温度（℃）
   没用磁力计，yaw 漂不漂看通道 2：车不动时它本来不变，走了多少就是漂了多少，云台有没有力、转没转都一样 */
static void Tuner_GetImuWave(float ch[PC_LINK_WAVE_CHANNELS])
{
    InsFeedback_t imu;
    GimbalFeedback_t gimbal_fb;

    INS_GetFeedback(&imu);
    Gimbal_GetFeedback(&gimbal_fb);
    ch[0] = imu.yaw_deg;
    ch[1] = gimbal_fb.yaw_rel_deg;
    ch[2] = Tuner_YawOffset(GIMBAL_MODE_IMU, &gimbal_fb);
    ch[3] = imu.pitch_deg;
    ch[4] = gimbal_fb.pitch_rel_deg;
    ch[5] = imu.yaw_rate_dps;
    ch[6] = imu.pitch_rate_dps;
    ch[7] = INS_GetTemp();
}

void Tuner_SendWave(uint32_t now_tick)
{
    if ((tuner_wave_on == 0U) || ((tuner_cycle % TUNER_WAVE_PERIOD) != 0U))
    {
        return;
    }

    if (tuner_wave.samples == 0U)
    {
        tuner_wave.first_ms = now_tick;
    }
    if (tuner_wave.group == TUNER_GROUP_IMU)
    {
        Tuner_GetImuWave(tuner_wave.ch[tuner_wave.samples]);
    }
    else
    {
        Gimbal_GetWave(tuner_wave.group, tuner_wave.ch[tuner_wave.samples]);
    }
    tuner_wave.samples++;
    if (tuner_wave.samples >= PC_LINK_WAVE_SAMPLES)
    {
        Tuner_Send(PC_LINK_CMD_WAVE_BATCH, &tuner_wave, sizeof(tuner_wave));
        tuner_wave.samples = 0U;
    }
}

/* ---- 收 ---- */

static uint8_t Tuner_SysCtrl(const PcLink_SysCtrl_t *request, const InsFeedback_t *imu,
                             const GimbalFeedback_t *gimbal_fb)
{
    switch (request->action)
    {
    case PC_LINK_SYS_WAVE_STOP:
        tuner_wave_on = 0U;
        return PC_LINK_RESULT_OK;
    case PC_LINK_SYS_WAVE_START:
        return Tuner_StartWave(request->arg);
    case PC_LINK_SYS_RESET_PARAMS:
        return (Gimbal_ResetParams() == HAL_OK) ? PC_LINK_RESULT_OK : PC_LINK_RESULT_READONLY;
    case PC_LINK_SYS_GIMBAL_MODE:
        return Tuner_SetMode(request->arg, imu, gimbal_fb);
    case PC_LINK_SYS_CHASSIS_SPIN:
        return Tuner_SetSpin(request->arg);
    default:
        return PC_LINK_RESULT_ERROR;
    }
}

/* 处理一帧。data 比这种帧该有的短就不理 */
static void Tuner_ProcessFrame(const PcLink_TunerFrame_t *frame, const InsFeedback_t *imu,
                               const GimbalFeedback_t *gimbal_fb)
{
    /* 帧里的 data 没有对齐，先拷进对应的结构体再用 */
    PcLink_ParamSet_t param_set;
    PcLink_StepTest_t step_test;
    PcLink_SysCtrl_t sys_ctrl;
    uint16_t param_id;
    float value;

    switch (frame->cmd)
    {
    case PC_LINK_CMD_PARAM_SET:
        if (frame->len >= sizeof(param_set))
        {
            memcpy(&param_set, frame->data, sizeof(param_set));
            Tuner_WriteParam(&param_set);
        }
        break;

    case PC_LINK_CMD_PARAM_GET:
        if (frame->len >= sizeof(param_id))
        {
            memcpy(&param_id, frame->data, sizeof(param_id));
            if (param_id == PC_LINK_PARAM_ALL)
            {
                tuner_report_on = 1U;
                tuner_report_index = 0U;
                tuner_report_seq = frame->seq;
            }
            else
            {
                uint8_t result = (Tuner_FindParam(param_id, &value) >= 0) ? PC_LINK_RESULT_OK : PC_LINK_RESULT_UNKNOWN;
                Tuner_SendParam(param_id, value, result);
            }
        }
        break;

    case PC_LINK_CMD_STEP_TEST:
        if (frame->len >= sizeof(step_test))
        {
            memcpy(&step_test, frame->data, sizeof(step_test));
            Tuner_SendAck(frame->cmd, frame->seq, Tuner_StartExcite(&step_test, gimbal_fb));
        }
        break;

    case PC_LINK_CMD_SYS_CTRL:
        if (frame->len >= sizeof(sys_ctrl))
        {
            memcpy(&sys_ctrl, frame->data, sizeof(sys_ctrl));
            Tuner_SendAck(frame->cmd, frame->seq, Tuner_SysCtrl(&sys_ctrl, imu, gimbal_fb));
        }
        break;

    default:
        break;
    }
}

void Tuner_Update(const InsFeedback_t *imu, const GimbalFeedback_t *gimbal_fb,
                  GimbalCmd_t *gimbal_cmd, ChassisCmd_t *chassis_cmd)
{
    PcLink_TunerFrame_t frame;
    PcLink_RobotCmd_t robot_cmd;

    tuner_cycle++;

    /* 1. 收到的调参帧 */
    while (PcLink_TakeTunerFrame(&frame) != 0U)
    {
        Tuner_ProcessFrame(&frame, imu, gimbal_fb);
    }

    /* 2. 该退出的退出 */
    if ((PcLink_IsPcAlive(TUNER_PC_TIMEOUT_MS) == 0U) || (PcLink_GetRobotCmd(&robot_cmd) != 0U))
    {
        tuner_mode = GIMBAL_MODE_RELAX;
        tuner_wave_on = 0U;
        tuner_report_on = 0U;
    }
    if (Tuner_CheckMode(tuner_mode, imu, gimbal_fb) != PC_LINK_RESULT_OK)
    {
        tuner_mode = GIMBAL_MODE_RELAX;
    }

    /* 3. 读全部参数的那一轮 */
    if ((tuner_report_on != 0U) && ((tuner_cycle % TUNER_REPORT_PERIOD) == 0U))
    {
        Tuner_ReportNext();
    }

    /* 4. 给云台、底盘的指令。没使能就不动它们，听 robot_cmd 的 */
    if (tuner_mode == GIMBAL_MODE_RELAX)
    {
        tuner_excite.type = PC_LINK_EXCITE_STOP;    /* 再使能时不接着发，也不接着转 */
        tuner_spin = 0U;
        return;
    }
    gimbal_cmd->mode = tuner_mode;
    gimbal_cmd->yaw_deg = tuner_hold_deg[TUNER_YAW];
    gimbal_cmd->pitch_deg = tuner_hold_deg[TUNER_PITCH];
    if (tuner_excite.type != PC_LINK_EXCITE_STOP)
    {
        if (tuner_excite.axis == TUNER_YAW)
        {
            gimbal_cmd->yaw_deg += Tuner_ExciteOffset();
        }
        else
        {
            gimbal_cmd->pitch_deg += Tuner_ExciteOffset();
        }
    }
    /* 和 robot_cmd 一样看云台实际在不在 IMU 模式。平移速度 robot_cmd 已经给了 0 */
    if ((tuner_spin != 0U) && (gimbal_fb->mode == GIMBAL_MODE_IMU))
    {
        chassis_cmd->mode = CHASSIS_MODE_SPIN;
    }
}
