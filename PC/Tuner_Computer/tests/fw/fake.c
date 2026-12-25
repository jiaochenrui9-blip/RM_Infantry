/*
 * 假的外设：时钟、IMU、CAN 上的两个 JM、接车端 ESP32 的串口（DMA）、接树莓派的 USB 虚拟串口。和 Gimbal_test_JM 的真代码编在一起，
 * test_firmware.py 用 fw_* 驱动它：每调一次 fw_step 走 1 ms，跑一遍真的 Robot_Loop。
 */

#include "main.h"

#include <string.h>

#include "BMI088.h"
#include "can.h"
#include "can_bus.h"
#include "ins.h"
#include "ins_config.h"
#include "pc_link_usb.h"
#include "robot.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usbd_cdc_if.h"

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan);    /* robot.c 里真的那个 */

/* ---- 时钟 ---- */

static uint32_t fake_tick;
static uint8_t fake_error;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim10;

uint32_t HAL_GetTick(void)
{
    return fake_tick;
}

HAL_StatusTypeDef HAL_TIM_Base_Start(TIM_HandleTypeDef *htim)
{
    (void)htim;
    return HAL_OK;
}

void Error_Handler(void)
{
    fake_error = 1U;
}

/* ---- IMU：直接给姿态解算的结果，每 1 ms 一个样本 ---- */

SPI_HandleTypeDef hspi1;
static InsFeedback_t fake_imu;
static uint8_t fake_imu_ready;

uint8_t INS_Init(SPI_HandleTypeDef *hspi, TIM_HandleTypeDef *htim)
{
    (void)hspi;
    (void)htim;
    return 0U;
}

void INS_GyroDrdy(uint32_t now_us)
{
    (void)now_us;
}

uint8_t INS_IsSampleReady(void)
{
    return fake_imu_ready;
}

uint32_t INS_GetSampleUs(void)
{
    return 0U;
}

void INS_Update(uint32_t now_tick)
{
    (void)now_tick;
    fake_imu_ready = 0U;
}

void INS_GetFeedback(InsFeedback_t *feedback)
{
    *feedback = fake_imu;
}

float INS_GetTemp(void)
{
    return INS_TEMP_TARGET_C;
}

void BMI088_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    (void)hspi;
}

void BMI088_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    (void)hspi;
}

/* ---- CAN1：两个 JM 和板间帧 0x110；CAN2：发射的大疆电机，不回话，只记下发给它们的 0x200 ---- */

typedef struct
{
    uint8_t online;         /* 通着电：收到指令会回 */
    uint16_t fault;
    int32_t position;       /* 0.0001 rad */
    int16_t velocity;       /* 0.1 rad/s */
    int16_t iq_ma;          /* 正在出的电流，桥关着是 0 */
    uint8_t asked;          /* 收到过指令，还没回 */
    uint8_t asked_status;
} FakeJm_t;

CAN_TypeDef fake_can1;
CAN_TypeDef fake_can2;
CAN_HandleTypeDef hcan1 = {CAN1};
CAN_HandleTypeDef hcan2 = {CAN2};

static FakeJm_t fake_jm[64];                /* 下标是节点号 */
static uint8_t fake_chassis_frame[8];       /* 最近一帧 0x110 */
static uint8_t fake_shoot_frame[8];         /* 最近一帧 0x200（CAN2） */
static CAN_RxHeaderTypeDef fake_rx_header;
static uint8_t fake_rx_data[8];

HAL_StatusTypeDef CAN_Bus_ConfigStdIdList(CAN_HandleTypeDef *hcan, uint32_t filter_bank, uint32_t slave_start_bank,
                                          const uint16_t std_ids[4])
{
    (void)hcan;
    (void)filter_bank;
    (void)slave_start_bank;
    (void)std_ids;
    return HAL_OK;
}

HAL_StatusTypeDef CAN_Bus_ConfigStdIdMask(CAN_HandleTypeDef *hcan, uint32_t filter_bank, uint32_t slave_start_bank,
                                          uint16_t std_id, uint16_t std_id_mask)
{
    (void)hcan;
    (void)filter_bank;
    (void)slave_start_bank;
    (void)std_id;
    (void)std_id_mask;
    return HAL_OK;
}

HAL_StatusTypeDef CAN_Bus_StartRxFifo0(CAN_HandleTypeDef *hcan)
{
    (void)hcan;
    return HAL_OK;
}

HAL_StatusTypeDef CAN_Bus_SendStdData(CAN_HandleTypeDef *hcan, uint16_t std_id, const uint8_t *data, uint8_t length)
{
    FakeJm_t *jm = &fake_jm[std_id & 0x3FU];

    if (hcan == &hcan2)
    {
        if (std_id == 0x200U)
        {
            memcpy(fake_shoot_frame, data, length);
        }
        return HAL_OK;
    }
    if (std_id == 0x110U)
    {
        memcpy(fake_chassis_frame, data, length);
        return HAL_OK;
    }

    jm->asked = 1U;
    if ((std_id & 0xFFC0U) == 0x4C0U)       /* 电流指令 */
    {
        jm->iq_ma = (int16_t)(data[0] | ((uint16_t)data[1] << 8));
    }
    else if (data[0] == 0x02U)              /* DISABLE */
    {
        jm->iq_ma = 0;
    }
    else if (data[0] == 0x10U)              /* GET_STATUS */
    {
        jm->asked_status = 1U;
    }
    return HAL_OK;
}

HAL_StatusTypeDef CAN_Bus_ReadFifo0(CAN_HandleTypeDef *hcan, CAN_RxHeaderTypeDef *header, uint8_t data[8])
{
    (void)hcan;
    *header = fake_rx_header;
    memcpy(data, fake_rx_data, 8U);
    return HAL_OK;
}

/* 一个电机回一帧，走真的接收回调 */
static void Fake_JmReply(uint32_t std_id)
{
    fake_rx_header = (CAN_RxHeaderTypeDef){.StdId = std_id, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U};
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan1);
}

/* 回上个周期的指令。真电机问状态的那一轮只回 0x380，这里 0x300 照样回：反馈每个周期都新，才能和仿真车逐点比 */
static void Fake_JmPoll(uint32_t id)
{
    FakeJm_t *jm = &fake_jm[id];

    if ((jm->online == 0U) || (jm->asked == 0U))
    {
        return;
    }
    if (jm->asked_status != 0U)
    {
        memset(fake_rx_data, 0, sizeof(fake_rx_data));
        fake_rx_data[1] = (uint8_t)jm->fault;
        fake_rx_data[2] = (uint8_t)(jm->fault >> 8);
        Fake_JmReply(0x380U + id);
    }
    memset(fake_rx_data, 0, sizeof(fake_rx_data));
    memcpy(&fake_rx_data[0], &jm->position, sizeof(jm->position));
    memcpy(&fake_rx_data[4], &jm->velocity, sizeof(jm->velocity));
    Fake_JmReply(0x300U + id);
    jm->asked = 0U;
    jm->asked_status = 0U;
}

/* ---- 串口：921600 bps，两个方向都是 1 ms 最多 92 个字节 ---- */

#define FAKE_UART_BYTES_PER_MS  92U

static USART_TypeDef fake_usart1;
static DMA_HandleTypeDef fake_dma_rx;
UART_HandleTypeDef huart1 = {&fake_usart1, &fake_dma_rx, HAL_UART_STATE_READY};

static uint8_t *fake_rx_ring;               /* 固件给的循环接收缓冲 */
static uint32_t fake_rx_ring_len;

static const uint8_t *fake_tx_data;         /* 正在发的，直接从固件的缓冲里读：它提前改了缓冲，发出去的就是坏的 */
static uint16_t fake_tx_left;
static uint8_t fake_tx_out[4096];           /* 发出去的，等 Python 来取 */
static uint16_t fake_tx_out_len;

HAL_StatusTypeDef HAL_DMA_Start(DMA_HandleTypeDef *hdma, uint32_t src, uint32_t dst, uint32_t len)
{
    /* 固件把缓冲地址转成 uint32_t（STM32 是 32 位），64 位电脑上高 32 位没了：拿同一个 DLL 里别的变量的补上 */
    (void)src;
    fake_rx_ring = (uint8_t *)(((uintptr_t)&fake_rx_ring & ~(uintptr_t)0xFFFFFFFFU) | dst);
    fake_rx_ring_len = len;
    hdma->NDTR = len;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart, const uint8_t *data, uint16_t len)
{
    if (huart->gState != HAL_UART_STATE_READY)
    {
        return HAL_BUSY;
    }
    huart->gState = HAL_UART_STATE_BUSY_TX;
    fake_tx_data = data;
    fake_tx_left = len;
    return HAL_OK;
}

static void Fake_UartReceive(const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0U; i < len; i++)
    {
        fake_rx_ring[fake_rx_ring_len - fake_dma_rx.NDTR] = data[i];
        fake_dma_rx.NDTR = (fake_dma_rx.NDTR > 1U) ? (fake_dma_rx.NDTR - 1U) : fake_rx_ring_len;
    }
}

static void Fake_UartTransmit(void)
{
    uint16_t len = (fake_tx_left < FAKE_UART_BYTES_PER_MS) ? fake_tx_left : FAKE_UART_BYTES_PER_MS;

    if (huart1.gState == HAL_UART_STATE_READY)
    {
        return;
    }
    memcpy(&fake_tx_out[fake_tx_out_len], fake_tx_data, len);
    fake_tx_out_len = (uint16_t)(fake_tx_out_len + len);
    fake_tx_data += len;
    fake_tx_left = (uint16_t)(fake_tx_left - len);
    if (fake_tx_left == 0U)
    {
        huart1.gState = HAL_UART_STATE_READY;
    }
}

/* ---- USB 虚拟串口：对面（树莓派）一次写一包，板子没放行就写不进来；板子要发的等对面来取 ---- */

USBD_HandleTypeDef hUsbDeviceFS;
static USBD_CDC_HandleTypeDef fake_cdc;
static uint8_t fake_usb_irq_off;            /* USB 的中断关着 */
static uint8_t fake_usb_rx[64];             /* 收到的包都放这里：固件没处理完就放行，会被下一包盖掉 */
static uint8_t fake_usb_rx_ready;           /* 板子放行了，能收下一包 */
static const uint8_t *fake_usb_tx_data;     /* 正在发的，直接从固件的缓冲里读，理由同串口 */
static uint16_t fake_usb_tx_len;

void HAL_NVIC_DisableIRQ(int irq)
{
    (void)irq;
    fake_usb_irq_off = 1U;
}

void HAL_NVIC_EnableIRQ(int irq)
{
    (void)irq;
    fake_usb_irq_off = 0U;
}

/* 固件在主循环里动 USB 时要关着它的中断；正在发、没插的时候 CDC_Transmit_FS 不能调。做错了就当进了 Error_Handler */
uint8_t CDC_Transmit_FS(uint8_t *Buf, uint16_t Len)
{
    if ((fake_usb_irq_off == 0U) || (hUsbDeviceFS.pClassData == NULL) || (fake_cdc.TxState != 0U))
    {
        Error_Handler();
        return USBD_BUSY;
    }
    fake_cdc.TxState = 1U;
    fake_usb_tx_data = Buf;
    fake_usb_tx_len = Len;
    return USBD_OK;
}

uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *pdev)
{
    if (fake_usb_irq_off == 0U)
    {
        Error_Handler();
    }
    if (pdev->pClassData == NULL)
    {
        return USBD_FAIL;
    }
    fake_usb_rx_ready = 1U;
    return USBD_OK;
}

/* ---- 给 Python 的 ---- */

/* 上电。返回 0：固件没进 Error_Handler */
uint8_t fw_init(void)
{
    Robot_Init();
    return fake_error;
}

/* 到现在为止进没进过 Error_Handler */
uint8_t fw_get_error(void)
{
    return fake_error;
}

/* 插上（库自己放行第一包）、拔掉 USB */
void fw_usb_plug(uint8_t in)
{
    fake_cdc.TxState = 0U;
    fake_usb_rx_ready = in;
    hUsbDeviceFS.pClassData = (in != 0U) ? &fake_cdc : NULL;
    hUsbDeviceFS.dev_state = (in != 0U) ? USBD_STATE_CONFIGURED : USBD_STATE_DEFAULT;
}

/* 对面写一包（最多 64 B）。返回 1：板子收下了；0：还没放行 */
uint8_t fw_usb_write(const uint8_t *data, uint16_t len)
{
    if (fake_usb_rx_ready == 0U)
    {
        return 0U;
    }
    fake_usb_rx_ready = 0U;
    memcpy(fake_usb_rx, data, len);
    PcLink_USB_RxCallback(fake_usb_rx, len);
    return 1U;
}

/* 对面来取一次，返回取走几个字节。out 要有 512 B */
uint16_t fw_usb_read(uint8_t *out)
{
    if (fake_cdc.TxState == 0U)
    {
        return 0U;
    }
    memcpy(out, fake_usb_tx_data, fake_usb_tx_len);
    fake_cdc.TxState = 0U;
    return fake_usb_tx_len;
}

/* 走 1 ms：电机回话、串口收 rx（最多 92 B）、串口发，再跑一遍主循环 */
void fw_step(const uint8_t *rx, uint16_t rx_len)
{
    fake_tick++;
    htim2.counter += 1000U;
    for (uint32_t id = 1U; id < 64U; id++)
    {
        Fake_JmPoll(id);
    }
    Fake_UartReceive(rx, rx_len);
    Fake_UartTransmit();
    fake_imu_ready = 1U;
    Robot_Loop();
}

/* 取走固件从串口发出来的字节，返回几个。out 要有 4096 B，每个 fw_step 后都取 */
uint16_t fw_take_tx(uint8_t *out)
{
    uint16_t len = fake_tx_out_len;

    memcpy(out, fake_tx_out, len);
    fake_tx_out_len = 0U;
    return len;
}

void fw_set_imu(uint8_t valid, float yaw_deg, float yaw_rate_dps, float pitch_deg, float pitch_rate_dps)
{
    fake_imu = (InsFeedback_t){valid, yaw_deg, pitch_deg, yaw_rate_dps, pitch_rate_dps};
}

/* 电机的状态：通没通电、故障码、位置（0.0001 rad）、速度（0.1 rad/s），电机自己的正方向 */
void fw_set_motor(uint8_t id, uint8_t online, uint16_t fault, int32_t position, int16_t velocity)
{
    fake_jm[id].online = online;
    fake_jm[id].fault = fault;
    fake_jm[id].position = position;
    fake_jm[id].velocity = velocity;
}

/* 电机正在出的电流，A，电机自己的正方向 */
float fw_get_current(uint8_t id)
{
    return (float)fake_jm[id].iq_ma * 0.001f;
}

/* 发给底盘板的 0x110 和发给发射电机的 0x200 */
void fw_get_frames(uint8_t chassis[8], uint8_t shoot[8])
{
    memcpy(chassis, fake_chassis_frame, 8U);
    memcpy(shoot, fake_shoot_frame, 8U);
}
