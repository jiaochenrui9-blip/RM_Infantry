#include "robot.h"

#include <math.h>

#include "main.h"
#include "can.h"

#include "can_bus.h"
#include "jm.h"
#include "user_math.h"

/*
 * JM 单电机测试：F405 板 CAN1（PB8/PB9，收发器 STB 在 PC1 初始化拉低）上只接一个 YHorizon-JM（原生协议），
 * 驱动用 Shared/Devices/JM，和底盘、云台用的同一份。
 * 下面的 jm_* 变量用 OpenOCD 不停核读写（tools/jm_watch.py），也可以在调试器里暂停改。步骤见 notes.md「上板步骤」：
 *   1. 手转：jm_test_enable = 0，电机没力，看 jm_motor.position_rad、velocity_rad_s 怎么变
 *   2. 电流方向：jm_test_enable = 1，jm_test_current_a 给小电流，看往哪边转
 * 1.6 固件没有指令超时（1.8 有 50 ms 租约）：主控板停住（断点、暂停、烧录、复位）时 1.6 电机一直保持最后一条电流，
 * 这里的限速也管不到。停住主控板之前先把 jm_test_enable 清 0；主控板重新跑起来后，驱动发的第二帧就是 DISABLE。
 * 电机不回话时（节点号不对）：CAN1 什么标准帧都收，驱动用不到的记在 jm_test_rx_log 里；外面还能经 jm_test_tx_frame
 * 发任意一帧，脚本的 scan、info、iq、clear 就是这样发的管理帧。
 */

#define JM_TEST_NODE_ID             2U      /* 上电时测的节点号，运行中可经 jm_test_new_id 换（1~63） */
#define JM_TEST_NODE_ID_MAX         63U     /* 原生固件的节点号是 1~63 */
#define JM_TEST_CURRENT_LIMIT_A     1.0f    /* jm_test_current_a 超过就限到这里（RS02 输出轴约 0.86 N·m），防手误 */
/* 直接给电流没有速度环，空载会一直加速，实测能到约 20 rad/s。输出轴超过这个速度就给 0（不管哪个方向），
   降下来再接着出力，所以最多转到这个速度附近。约 1 圈/秒 */
#define JM_TEST_SPEED_LIMIT_RAD_S   6.0f

/* 驱动用的两种回帧（功能基址 + 节点号），记录里不记 */
#define JM_TEST_ID_FEEDBACK         0x300U
#define JM_TEST_ID_STATUS           0x380U

/* 什么标准帧都收。CAN1 的组 3 是 jm.c 收 0x300~0x3FF 用的；组 0~2 在别的工程里给了大疆电机、RS05、板间帧 0x110 */
#define JM_TEST_LOG_FILTER_BANK     4U
#define JM_TEST_RX_LOG_SIZE         16U

typedef struct
{
    uint16_t id;            /* 标准帧 ID */
    uint8_t dlc;
    uint8_t data[8];
} TestFrame_t;

static JM_Manager_t robot_can1;
/* 驱动的电机。节点号只存在 jm_motor.id 里，要换经 jm_test_new_id */
static JM_Motor_t jm_motor;
/* 外面改：jm_test_enable 为 1 时输出 jm_test_current_a（A）；为 0 时关桥，电机没力。
   这几个测试变量都是外面写、程序读，或者程序写、外面读，不加 volatile 的话优化会只读一次、或者把写删掉 */
static volatile uint8_t jm_test_enable;
static volatile float jm_test_current_a;
/* 外面写 1~63 换成测这个节点：程序先把 jm_test_enable 清 0，等驱动给原来那个发出 DISABLE，再从头注册新的，
   换完清 0。不在 1~63 的不换，同样清 0 */
static volatile uint8_t jm_test_new_id;
/* 现在这个电机最近一帧 0x380（GET_STATUS 的应答或主动上报）原样：Byte0 状态、Byte1~2 故障、Byte3~4 母线电压、
   Byte5~6 板温、Byte7 警告和模式。驱动只存了故障和警告。jm_test_status_tick 是收到时的 HAL tick，0 是还没收到 */
static volatile uint8_t jm_test_status[8];
static volatile uint32_t jm_test_status_tick;
/* 收到的帧，驱动用掉的（现在这个电机的 0x300、0x380）不记：环形记录，jm_test_rx_count 是记过的总数，
   最新一帧在 jm_test_rx_log[(jm_test_rx_count - 1) % 16]。接收中断里写 */
static volatile TestFrame_t jm_test_rx_log[JM_TEST_RX_LOG_SIZE];
static volatile uint32_t jm_test_rx_count;
/* 外面要发的一帧：先填 jm_test_tx_frame，再把 jm_test_tx_pending 置 1。程序发进邮箱后清 0；
   ID 或 DLC 不合法发不了时改成 2 */
static volatile TestFrame_t jm_test_tx_frame;
static volatile uint8_t jm_test_tx_pending;
static uint32_t robot_last_tick;

/* 驱动用掉的帧（现在这个电机 DLC 8 的 0x300、0x380）不记，免得 1 kHz 的反馈把别的帧冲掉；0x380 原样存进 jm_test_status。
   过滤器只放标准数据帧进来 */
static void TestRx_Add(const CAN_RxHeaderTypeDef *header, const uint8_t data[8])
{
    volatile TestFrame_t *entry;

    if (header->DLC == 8U)
    {
        if (header->StdId == JM_TEST_ID_FEEDBACK + jm_motor.id)
        {
            return;
        }
        if (header->StdId == JM_TEST_ID_STATUS + jm_motor.id)
        {
            for (uint8_t i = 0U; i < 8U; i++)
            {
                jm_test_status[i] = data[i];
            }
            jm_test_status_tick = HAL_GetTick();
            return;
        }
    }

    entry = &jm_test_rx_log[jm_test_rx_count % JM_TEST_RX_LOG_SIZE];
    entry->id = (uint16_t)header->StdId;
    entry->dlc = (uint8_t)header->DLC;
    for (uint8_t i = 0U; i < 8U; i++)
    {
        entry->data[i] = data[i];
    }
    jm_test_rx_count++;
}

/* 发外面填的那一帧 */
static void TestFrame_SendPending(void)
{
    uint8_t data[8];
    HAL_StatusTypeDef status;

    for (uint8_t i = 0U; i < 8U; i++)
    {
        data[i] = jm_test_tx_frame.data[i];
    }
    status = CAN_Bus_SendStdData(&hcan1, jm_test_tx_frame.id, data, jm_test_tx_frame.dlc);

    if (status == HAL_OK)
    {
        jm_test_tx_pending = 0U;
    }
    else if (status == HAL_ERROR)
    {
        jm_test_tx_pending = 2U;        /* ID 超过 0x7FF 或 DLC 超过 8；邮箱满（HAL_BUSY）就下次再发 */
    }
}

/* 从头注册成新节点号：驱动里这个电机的状态全清，第一帧先问状态、第二帧 DISABLE（见 jm.h 开头的重发缓存）。
   接收中断也在用 manager 和 jm_motor（JM_Manager_ProcessRxFrame、TestRx_Add），关着中断换 */
static void TestMotor_Switch(uint8_t id)
{
    __disable_irq();
    (void)JM_Manager_Init(&robot_can1, &hcan1);
    (void)JM_Register(&robot_can1, &jm_motor, id);
    for (uint8_t i = 0U; i < 8U; i++)
    {
        jm_test_status[i] = 0U;
    }
    jm_test_status_tick = 0U;
    __enable_irq();
}

void Robot_Init(void)
{
    if ((JM_Manager_Init(&robot_can1, &hcan1) != HAL_OK) ||
        (JM_Register(&robot_can1, &jm_motor, JM_TEST_NODE_ID) != HAL_OK))
    {
        Error_Handler();
    }

    /* 什么标准数据帧都收（ID 掩码全 0）。然后 JM_Manager_Start 配 0x300~0x3FF 的过滤器（组 3），
       启动 CAN1 和接收中断 */
    if ((CAN_Bus_ConfigStdIdMask(&hcan1, JM_TEST_LOG_FILTER_BANK, 14U, 0U, 0U) != HAL_OK) ||
        (JM_Manager_Start(&robot_can1) != HAL_OK))
    {
        Error_Handler();
    }

    robot_last_tick = HAL_GetTick();
}

void Robot_Loop(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t new_id;
    float current;

    if (now == robot_last_tick)
    {
        return;
    }
    robot_last_tick = now;

    /* 1. 换节点号：先关原来那个（驱动发出 DISABLE 后 driving 变 0）再换，新的也从没力开始 */
    new_id = jm_test_new_id;
    if (new_id != 0U)
    {
        jm_test_enable = 0U;
        if (jm_motor.driving == 0U)
        {
            if (new_id <= JM_TEST_NODE_ID_MAX)
            {
                TestMotor_Switch(new_id);
            }
            jm_test_new_id = 0U;
        }
    }

    /* 2. 电机：每 1 ms 一帧（驱动按 enable 发 Iq、DISABLE 或 GET_FEEDBACK，每 100 ms 换成 GET_STATUS）。
          出力时实际发出去的电流就是 jm_motor.current_a */
    current = Math_Clamp(jm_test_current_a, -JM_TEST_CURRENT_LIMIT_A, JM_TEST_CURRENT_LIMIT_A);
    if (fabsf(jm_motor.velocity_rad_s) > JM_TEST_SPEED_LIMIT_RAD_S)
    {
        current = 0.0f;
    }
    JM_SetCurrent(&jm_motor, jm_test_enable, current);
    (void)JM_Manager_SendAll(&robot_can1);

    /* 3. 外面填的那一帧：放在电机帧后面，邮箱不够时先让电机帧进去 */
    if (jm_test_tx_pending == 1U)
    {
        TestFrame_SendPending();
    }
}

/* HAL 的 CAN 接收回调（本工程只有 CAN1）：每次读一帧，交给驱动（它只挑已注册电机的 0x300、0x380），
   再交给记录 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef header;
    uint8_t data[8];

    if (CAN_Bus_ReadFifo0(hcan, &header, data) != HAL_OK)
    {
        return;
    }

    JM_Manager_ProcessRxFrame(&robot_can1, &header, data);
    TestRx_Add(&header, data);
}
