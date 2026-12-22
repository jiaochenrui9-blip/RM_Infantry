#ifndef JM_H
#define JM_H

#include "main.h"

/*
 * YHorizon-JM 驱动板（本体灵足 RS02）原生 CAN 协议驱动，只用直接给电流（独立 Iq 指令）。
 * 协议：资料包 sdk/protocol/Motor CAN Protocol V1.0.md，开头「本固件实现标注」那几段是固件 1.6 的扩展；
 * 细节以固件源码 firmware/App/comm.c、servo.c 为准。
 * 帧格式：标准数据帧，1 Mbps，DLC 8，多字节小端；ID = 功能基址 + 节点号（1~63）。
 *
 * 电机只在收到指令时回帧（故障、警告新出现时主动发一帧 0x380 除外），每轮到一个电机就给它发一帧：
 *   出力                  → 0x4C0+ID：Iq，int16 mA，回 0x300+ID。要求运控外环 + 电流内环，都是上电默认，不用切模式
 *   不出力、上一条是电流  → DISABLE（0x200+ID，Byte0 = 0x02）：关桥、清掉保持的目标，回 0x280+ID（ACK，没有位置）
 *   不出力                → GET_FEEDBACK（0x200+ID，Byte0 = 0x11），回 0x300+ID
 *   每 JM_STATUS_PERIOD_MS → GET_STATUS（0x200+ID，Byte0 = 0x10）顶替这一帧，回 0x380+ID（故障、警告）；
 *                            要清指令超时的故障时，先用一轮发 CLEAR_FAULT（Byte0 = 0x04，回 0x280+ID），下一轮再问
 * 不出力不能发 0 A：桥还开着，固件也当作有指令；双编码器上电没定出圈数时，补定圈要关桥、没有指令才跑。
 * 0x300 里没有故障和警告：有故障时电流指令不回 0x300，GET_FEEDBACK 照回；多圈位置未建立不挡指令，
 * 电机照样按回退的单圈位置出力。0x380 的主动上报只在新出现时发一次，主机晚上电就收不到，所以定时问。
 *
 * 1.6 固件没有指令超时：最后一条非零电流一直保持，直到新指令、DISABLE 或故障，主机停发（断点、死机、CAN 断开）电机照样出力；
 * 1.8 固件带 50 ms 指令租约，超时后关桥并闩锁故障 bit7。不出力、DISABLE 已经发过、又没有别的故障时，驱动自动清它；
 * 别的故障不自动清，要断电或者外部发 CLEAR_FAULT。
 *
 * 重发缓存：管理帧的 Command + Sequence 和电机缓存的上一条应答相同时，固件只重发那条应答、不执行
 * （1.7 及更早；1.8 起下面这几种每次都执行，Sequence 照样加 1 不影响）。
 * DISABLE、CLEAR_FAULT、GET_STATUS 的应答进缓存，所以这三种每发一条 Sequence 加 1；主机复位后不知道电机缓存的是哪条，
 * 注册后的第一帧先发 GET_STATUS，之后的 DISABLE 就一定执行。GET_FEEDBACK 的应答不进缓存。
 *
 * ID 区：0x200 是广播 DISABLE，0x201~0x23F 是节点 1~63 的管理帧，和大疆电机的控制帧 0x200、反馈 0x201~ 重叠，
 * 不能和大疆电机挂在同一路；节点 16 的运控指令 ID 是 0x110，和板间帧相同，节点号别用 16。
 *
 * 用法和 RS05 manager 一样：一路 CAN 一个 manager，由装配层持有；模块把电机注册进去；装配层每 1 ms 调一次
 * JM_Manager_SendAll，CAN 接收回调里把读到的每一帧交给 JM_Manager_ProcessRxFrame。
 * 这一路 CAN 要开自动重发（.ioc 里 Automatic Retransmission = Enable）：电机的 0x300 比电流指令优先，
 * 关着时主机的帧输掉仲裁就直接丢。
 * 驱动只给协议的单位（A、rad、rad/s，输出轴）和电机自己的正方向；方向、中值由用它的模块处理。
 */

/* 一路最多几个电机：底盘 4 个 */
#define JM_MOTOR_MAX        4U
/* SendAll 每次最多发几帧（一个电机一帧，轮流）。F4 每路 CAN 只有 3 个发送邮箱：云台那路 2 个电机加板间 0x110
   正好 3 个，每个电机每 1 ms 一帧；底盘 4 个轮子每个 2 ms 一帧。一个电机一问一答，每 1 ms 4 帧，负载约 44%~54% */
#define JM_SEND_PER_CALL    2U
/* 每个电机隔多久问一次 GET_STATUS */
#define JM_STATUS_PERIOD_MS 100U

typedef struct
{
    uint8_t id;                 /* 节点号 1~63（原生镜像下用 yfoc-host 或板上按键设置），注册时写入 */
    uint8_t enable;             /* 1：出力；0：关桥 */
    float current_a;            /* Iq 指令，A；正电流使反馈的位置、速度增大。限幅由调用者做，驱动只钳到固件上限 */
    uint8_t driving;            /* 1：上一条实时指令是电流，桥可能开着，不出力时先发 DISABLE。
                                   注册时为 1：主机复位前电机可能还在出力 */
    uint8_t sequence;           /* 下一条 DISABLE / CLEAR_FAULT / GET_STATUS 用的 Sequence */
    uint8_t clear_sent;         /* 1：这个周期已经发过 CLEAR_FAULT，下一轮该问状态了 */
    uint32_t status_tick;       /* 上一次发 GET_STATUS 的 HAL tick */

    /* 反馈，接收中断里写、主循环直接读：每个字段是一次 32 位以内的写，读不到半个值 */
    float position_rad;         /* 输出轴连续多圈角度（不循环），零点是标零时的位置。上电时：双编码器定出圈数后
                                   在 4 圈输出轴里唯一；没定出（warning bit4）或单编码器只在零点 ±23.2° 内对 */
    float velocity_rad_s;       /* 输出轴角速度，0.1 rad/s 一格 */
    uint32_t feedback_tick;     /* 最后一次 0x300 的 HAL tick，0 表示还没收到过 */
    uint16_t fault;             /* 0x380：bit0 过温、1 过流、3 欠压、4 编码器、7 指令超时（1.8 租约到期）、10 校准、11 电流采样。
                                   都是闩锁的，驱动只自动清 bit7（条件见文件开头） */
    uint8_t warning;            /* 0x380 Byte7 bit0~4：bit0 板温 ≥ 80 °C，bit4 多圈位置未建立（单编码器不报）。
                                   还没收到过 0x380 时按 bit4 置位算 */
} JM_Motor_t;

typedef struct
{
    CAN_HandleTypeDef *hcan;
    JM_Motor_t *motors[JM_MOTOR_MAX];
    uint8_t count;
    uint8_t next;               /* SendAll 下一个发的电机（下标，轮流） */
} JM_Manager_t;

HAL_StatusTypeDef JM_Manager_Init(JM_Manager_t *manager, CAN_HandleTypeDef *hcan);
/* 在 JM_Manager_Start() 之前注册。会清空 motor；id 不在 1~63、和已注册的重复、满了都返回 HAL_ERROR。 */
HAL_StatusTypeDef JM_Register(JM_Manager_t *manager, JM_Motor_t *motor, uint8_t id);
/* 配一个收 0x300~0x3FF 标准数据帧的过滤器：CAN1 用组 3、CAN2 用组 17（见 can_bus.h），再启动 CAN 和接收中断。 */
HAL_StatusTypeDef JM_Manager_Start(JM_Manager_t *manager);
/* 每 1 ms 调一次：轮流给 JM_SEND_PER_CALL 个电机各发一帧（见文件开头），电机不多于这个数时每次都发全部。
   一个电机没发出去不影响后面的，返回第一个出错的状态；3 个发送邮箱都满时是 HAL_BUSY。 */
HAL_StatusTypeDef JM_Manager_SendAll(JM_Manager_t *manager);
/* 在 CAN 接收回调（中断）里调：只处理已注册电机的 0x300（反馈）和 0x380（状态），扩展帧、别的 ID 直接忽略。 */
void JM_Manager_ProcessRxFrame(JM_Manager_t *manager, const CAN_RxHeaderTypeDef *header,
                               const uint8_t data[8]);

/* enable 为 0：关桥，current_a 不用；为 1：输出 current_a（A）。下一次轮到这个电机时生效。 */
void JM_SetCurrent(JM_Motor_t *motor, uint8_t enable, float current_a);
/* timeout_ms 内收到过反馈、没有故障、多圈位置已建立，返回 1。故障和多圈未建立靠定时问的 0x380，
   最晚 JM_STATUS_PERIOD_MS 后反映出来（电机主动上报的那帧收到了就立刻反映）。
   问状态那一轮没有 0x300，底盘每个电机 4 ms 没有反馈，timeout_ms 要比这长。 */
uint8_t JM_IsOnline(const JM_Motor_t *motor, uint32_t now_tick, uint32_t timeout_ms);

#endif /* JM_H */
