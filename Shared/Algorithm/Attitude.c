#include "Attitude.h"

#include <math.h>
#include <stddef.h>

/*
 * 只用陀螺仪和加速度计的 Mahony 姿态解算。状态是四元数 q，每个样本做两件事：
 *   1. 安静时用加速度计纠正倾角：静止时加速度计指向“上”，拿它和 q 推出的“上”做叉乘，
 *      得到把后者转向前者的轴和角度，乘 KP 加进角速度。倾角误差按 1/KP 秒的时间常数收敛；
 *   2. 把角速度积分进 q，再算欧拉角。
 * 叉乘出来的修正轴总是水平的，所以加速度计纠不了 yaw，yaw 只靠陀螺仪积分。
 * 不设积分项：零偏开机时标定扣掉，yaw 的零偏加速度计又看不到。
 */

#define ATTITUDE_RAD_PER_DEG       0.01745329251994329577f
#define ATTITUDE_DEG_PER_RAD       57.295779513082320876f

#define ATTITUDE_KP                0.5f     /* 1/s */
/* 角速度的模、加速度的模离 1 g 的差，有一个超过门限就算在振 */
#define ATTITUDE_QUIET_GYRO_DPS    10.0f
#define ATTITUDE_QUIET_ACC_G       0.1f
#define ATTITUDE_QUIET_TIME_S      0.2f     /* 连续安静这么久才用加速度计 */
/* 初始化要求加速度的模在这个范围里 */
#define ATTITUDE_INIT_ACC_MIN_G    0.8f
#define ATTITUDE_INIT_ACC_MAX_G    1.2f

static Attitude_Data_t ATTITUDE_DATA = {.q = {1.0f}};

static float Attitude_Norm3(const float v[3])
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static void Attitude_UpdateEuler(void)
{
    const float *q = ATTITUDE_DATA.q;
    const float sin_pitch = 2.0f * (q[0] * q[2] - q[1] * q[3]);

    /* 舍入误差会让 sin_pitch 超出 ±1 一点，asinf 会给 NAN，先夹住 */
    ATTITUDE_DATA.pitch_deg = asinf(fmaxf(-1.0f, fminf(1.0f, sin_pitch))) * ATTITUDE_DEG_PER_RAD;
    ATTITUDE_DATA.yaw_deg = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]),
                                   1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3])) * ATTITUDE_DEG_PER_RAD;
}

/* 四元数运动学 q' = 1/2 q ⊗ (0, w)：一步欧拉积分，再归一化。w 是机体系角速度，rad/s */
static void Attitude_Integrate(const float w[3], float dt_s)
{
    float *q = ATTITUDE_DATA.q;
    const float p[4] = {q[0], q[1], q[2], q[3]};    /* 右边全用积分前的值 */
    const float half_dt = 0.5f * dt_s;
    float norm;
    uint8_t i;

    q[0] += (-p[1] * w[0] - p[2] * w[1] - p[3] * w[2]) * half_dt;
    q[1] += (p[0] * w[0] + p[2] * w[2] - p[3] * w[1]) * half_dt;
    q[2] += (p[0] * w[1] - p[1] * w[2] + p[3] * w[0]) * half_dt;
    q[3] += (p[0] * w[2] + p[1] * w[1] - p[2] * w[0]) * half_dt;

    norm = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    for (i = 0U; i < 4U; i++)
    {
        q[i] /= norm;
    }
}

uint8_t Attitude_InitFromAcc(const float acc_g[3])
{
    const float norm = Attitude_Norm3(acc_g);
    float *q = ATTITUDE_DATA.q;
    float half_roll;
    float half_pitch;

    if ((norm <= ATTITUDE_INIT_ACC_MIN_G) || (norm >= ATTITUDE_INIT_ACC_MAX_G))
    {
        return 0U;
    }

    half_roll = 0.5f * atan2f(acc_g[1], acc_g[2]);
    half_pitch = 0.5f * atan2f(-acc_g[0], sqrtf(acc_g[1] * acc_g[1] + acc_g[2] * acc_g[2]));

    /* ZYX 欧拉角转四元数，yaw = 0 */
    q[0] = cosf(half_roll) * cosf(half_pitch);
    q[1] = sinf(half_roll) * cosf(half_pitch);
    q[2] = cosf(half_roll) * sinf(half_pitch);
    q[3] = -sinf(half_roll) * sinf(half_pitch);
    ATTITUDE_DATA.quiet_s = 0.0f;
    Attitude_UpdateEuler();
    return 1U;
}

void Attitude_Update(const BMI088_Data_t *imu, float dt_s)
{
    const float acc_norm = Attitude_Norm3(imu->acc_g);
    float w[3];
    uint8_t i;

    for (i = 0U; i < 3U; i++)
    {
        w[i] = imu->gyro_dps[i] * ATTITUDE_RAD_PER_DEG;
    }

    /* 振动时加速度计量到的不只是重力（离转轴有距离时，晃动的线加速度叠在上面），只按模的大小挑样本，
       挑出来的方向可能是偏的，会把倾角拉歪（实测小陀螺时 pitch 最多被拉偏约 24°，对照编码器），倾角歪了
       yaw 也跟着错。所以角速度大也算在振，在振就只积陀螺仪。
       平移加速时模仍接近 1 g、过得了门限，靠 KP 小来限制影响。 */
    if ((Attitude_Norm3(imu->gyro_dps) > ATTITUDE_QUIET_GYRO_DPS) ||
        (fabsf(acc_norm - 1.0f) > ATTITUDE_QUIET_ACC_G))
    {
        ATTITUDE_DATA.quiet_s = 0.0f;
    }
    else if (ATTITUDE_DATA.quiet_s < ATTITUDE_QUIET_TIME_S)
    {
        ATTITUDE_DATA.quiet_s += dt_s;
    }

    if (ATTITUDE_DATA.quiet_s >= ATTITUDE_QUIET_TIME_S)
    {
        const float *q = ATTITUDE_DATA.q;
        /* 世界系的“上”在机体系里的分量：静止时加速度计应该读到它 */
        const float up[3] = {2.0f * (q[1] * q[3] - q[0] * q[2]),
                             2.0f * (q[0] * q[1] + q[2] * q[3]),
                             1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2])};
        const float gain = ATTITUDE_KP / acc_norm;      /* 除以模：顺带把加速度归一化 */

        /* w += KP × (a × up)。叉乘的方向是把 up 转向 a 的转轴，大小是两者夹角的正弦 */
        w[0] += gain * (imu->acc_g[1] * up[2] - imu->acc_g[2] * up[1]);
        w[1] += gain * (imu->acc_g[2] * up[0] - imu->acc_g[0] * up[2]);
        w[2] += gain * (imu->acc_g[0] * up[1] - imu->acc_g[1] * up[0]);
    }

    Attitude_Integrate(w, dt_s);
    Attitude_UpdateEuler();
}

void Attitude_GetData(Attitude_Data_t *data)
{
    if (data != NULL)
    {
        *data = ATTITUDE_DATA;
    }
}
