#include "BMI088.h"

#include <math.h>
#include <string.h>

#define BMI088_ACC_CHIP_ID_REG       0x00u
#define BMI088_ACC_CHIP_ID_VALUE     0x1Eu
#define BMI088_ACC_DATA_REG          0x12u
#define BMI088_ACC_TEMP_REG          0x22u
#define BMI088_ACC_CONF_REG          0x40u
#define BMI088_ACC_RANGE_REG         0x41u
#define BMI088_ACC_PWR_CONF_REG      0x7Cu
#define BMI088_ACC_PWR_CTRL_REG      0x7Du
#define BMI088_ACC_SOFTRESET_REG     0x7Eu

#define BMI088_GYRO_CHIP_ID_REG      0x00u
#define BMI088_GYRO_CHIP_ID_VALUE    0x0Fu
#define BMI088_GYRO_DATA_REG         0x02u
#define BMI088_GYRO_RANGE_REG        0x0Fu
#define BMI088_GYRO_BANDWIDTH_REG    0x10u
#define BMI088_GYRO_LPM1_REG         0x11u
#define BMI088_GYRO_SOFTRESET_REG    0x14u
#define BMI088_GYRO_INT_CTRL_REG     0x15u
#define BMI088_GYRO_INT_IO_CONF_REG  0x16u   //INT3_INT4_IO_CONF
#define BMI088_GYRO_INT_IO_MAP_REG   0x18u   //INT3_INT4_IO_MAP

#define BMI088_SOFTRESET_VALUE       0xB6u
#define BMI088_ACC_PWR_ACTIVE        0x00u
#define BMI088_ACC_ENABLE            0x04u
#define BMI088_ACC_CONF_1600HZ_NORMAL 0xACu
#define BMI088_GYRO_NORMAL_MODE      0x00u
#define BMI088_GYRO_1000HZ_116HZ     0x02u
#define BMI088_GYRO_DRDY_ENABLE      0x80u   //bit7：打开新数据中断（陀螺仪默认关着，手册 4.7.2）
#define BMI088_GYRO_INT3_PP_HIGH     0x0Du   //INT3：bit1 = 0 推挽、bit0 = 1 高有效；INT4 没接，bit3、bit2 保持复位值（开漏）
#define BMI088_GYRO_DRDY_TO_INT3     0x01u   //bit0：新数据中断接到 INT3

#define BMI088_SPI_READ              0x80u
#define BMI088_SPI_WRITE             0x7Fu
#define BMI088_SPI_TIMEOUT_MS        100u

/* 原始值换成物理量，乘的系数都是整数 / 32768，float 里没有舍入误差（除以 16.384 就有，它在 float 里不准）。
   陀螺仪：满量程 2000 >> range °/s 对应 32768（手册表里的 16.384 ~ 262.144 LSB/°/s 是它的倒数）。
   加速度计：手册 5.3.4 的公式，满量程 1.5 × 2^(range+1) g 对应 32768（±6 g 时 5461.3 LSB/g，表里的典型灵敏度写的 5460） */
#define BMI088_DPS_PER_LSB           ((float)(2000u >> BMI088_GYRO_RANGE_SETTING) / 32768.0f)
#define BMI088_G_PER_LSB             (1.5f * (float)(2u << BMI088_ACC_RANGE_SETTING) / 32768.0f)

/* 读写哪一颗：加速度计、陀螺仪各有一个片选，温度在加速度计那颗上 */
#define BMI088_CHIP_GYRO             0u
#define BMI088_CHIP_ACC              1u

/* 一个样本分两段 DMA 读（隔 BMI088_TEMP_EVERY 个样本再加一段温度），每段第一个字节发地址。加速度计读的时候先回一个 dummy 字节（手册 6.1.2）：
   [0] 是发地址时收到的、[1] 是 dummy，数据从 [2] 开始；陀螺仪没有 dummy，数据从 [1] 开始。数据都是低字节在前 */
#define BMI088_ACC_RX_LEN            8u      /* 0x12 ~ 0x17：X、Y、Z */
#define BMI088_GYRO_RX_LEN           7u      /* 0x02 ~ 0x07：X、Y、Z */
#define BMI088_TEMP_RX_LEN           4u      /* 0x22 TEMP_MSB、0x23 TEMP_LSB */

/* 每这么多个样本读一次温度。温度寄存器 1.28 s 才更新一次（手册 5.3.7），每个样本都读是白读；
   1 kHz 采样时约 100 ms 一次，和每个样本都读比，用到的温度最多晚 100 ms */
#define BMI088_TEMP_EVERY            100u

typedef enum
{
    BMI088_STATE_NOT_INIT = 0,   /* Init 成功之前 StartSample 一律拒绝：DRDY 在 Init 中途就打开了 */
    BMI088_STATE_IDLE,
    BMI088_STATE_ACC,            /* DMA 正在读加速度计 */
    BMI088_STATE_GYRO,           /* 正在读陀螺仪 */
    BMI088_STATE_TEMP,           /* 正在读温度（隔 BMI088_TEMP_EVERY 个样本一次） */
    BMI088_STATE_READY           /* 该读的几段都读完了，等 GetSample 取走。这期间不启动下一次，RX 都不会变 */
} BMI088_State_t;

static SPI_HandleTypeDef *BMI088_SPI;
static volatile BMI088_State_t BMI088_STATE;
static uint8_t BMI088_IO_OK;     /* Init 里的阻塞读写有没有出过错 */

static uint8_t BMI088_TX[BMI088_ACC_RX_LEN];   /* 各段共用：[0] 每段开始前写成地址，后面的字节只为出时钟 */
static volatile uint8_t BMI088_ACC_RX[BMI088_ACC_RX_LEN];
static volatile uint8_t BMI088_GYRO_RX[BMI088_GYRO_RX_LEN];
static volatile uint8_t BMI088_TEMP_RX[BMI088_TEMP_RX_LEN];
/* 还要跳过几个样本才读温度。只在温度段读完时重新置数：读温度失败时它还是 0，下一个样本接着读，
   所以 READY 时 TEMP_RX 里总是完整读过一次的温度（初始化后第一个样本就读） */
static uint16_t BMI088_TEMP_SKIP;

static void BMI088_Deselect(void)
{
    HAL_GPIO_WritePin(BMI088_ACC_CS_GPIO_Port, BMI088_ACC_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BMI088_GYRO_CS_GPIO_Port, BMI088_GYRO_CS_Pin, GPIO_PIN_SET);
}

/* 拉低一颗的片选。每次传输完都两个一起拉高，所以进来时另一颗是高的 */
static void BMI088_Select(uint8_t chip)
{
    if (chip == BMI088_CHIP_ACC)
    {
        HAL_GPIO_WritePin(BMI088_ACC_CS_GPIO_Port, BMI088_ACC_CS_Pin, GPIO_PIN_RESET);
    }
    else
    {
        HAL_GPIO_WritePin(BMI088_GYRO_CS_GPIO_Port, BMI088_GYRO_CS_Pin, GPIO_PIN_RESET);
    }
}

/* 阻塞读一个寄存器，只在 Init 里用。加速度计要多收一个 dummy 字节 */
static uint8_t BMI088_ReadReg(uint8_t chip, uint8_t reg)
{
    uint8_t tx[3] = {(uint8_t)(reg | BMI088_SPI_READ), 0xFFu, 0xFFu};
    uint8_t rx[3] = {0u, 0u, 0u};
    uint16_t len = (chip == BMI088_CHIP_ACC) ? 3u : 2u;

    BMI088_Select(chip);
    if (HAL_SPI_TransmitReceive(BMI088_SPI, tx, rx, len, BMI088_SPI_TIMEOUT_MS) != HAL_OK)
    {
        BMI088_IO_OK = 0u;
    }
    BMI088_Deselect();
    return rx[len - 1u];
}

/* 阻塞写一个寄存器，只在 Init 里用。写完至少等 1 ms：
   两次写之间正常模式要隔 2 µs 以上，挂起模式要 1000 µs（手册第 6 章开头），加速度计复位后就在挂起模式；
   加速度计软复位后要 1 ms 启动（4.1.1），ACC_PWR_CTRL 写 4 以后要等 450 µs（第 3 章） */
static void BMI088_WriteReg(uint8_t chip, uint8_t reg, uint8_t value)
{
    uint8_t tx[2] = {(uint8_t)(reg & BMI088_SPI_WRITE), value};

    BMI088_Select(chip);
    if (HAL_SPI_Transmit(BMI088_SPI, tx, 2u, BMI088_SPI_TIMEOUT_MS) != HAL_OK)
    {
        BMI088_IO_OK = 0u;
    }
    BMI088_Deselect();
    HAL_Delay(1u);
}

uint8_t BMI088_Init(SPI_HandleTypeDef *hspi)
{
    uint8_t acc_id;
    uint8_t gyro_id;

    BMI088_SPI = hspi;
    BMI088_IO_OK = 1u;
    memset(BMI088_TX, 0xFF, sizeof(BMI088_TX));
    BMI088_Deselect();
    HAL_Delay(5u);

    /* 加速度计上电是 I2C 模式，片选来一个上升沿才切到 SPI（手册第 3 章）：先随便读一次，读到的值不对 */
    (void)BMI088_ReadReg(BMI088_CHIP_ACC, BMI088_ACC_CHIP_ID_REG);
    /* 两颗都软复位，回到默认配置。加速度计复位后又是 I2C 模式，再读一次切回 SPI；
       陀螺仪复位后 30 ms 内别通信（4.1.2） */
    BMI088_WriteReg(BMI088_CHIP_ACC, BMI088_ACC_SOFTRESET_REG, BMI088_SOFTRESET_VALUE);
    (void)BMI088_ReadReg(BMI088_CHIP_ACC, BMI088_ACC_CHIP_ID_REG);
    BMI088_WriteReg(BMI088_CHIP_GYRO, BMI088_GYRO_SOFTRESET_REG, BMI088_SOFTRESET_VALUE);
    HAL_Delay(30u);

    acc_id = BMI088_ReadReg(BMI088_CHIP_ACC, BMI088_ACC_CHIP_ID_REG);
    gyro_id = BMI088_ReadReg(BMI088_CHIP_GYRO, BMI088_GYRO_CHIP_ID_REG);
    if (BMI088_IO_OK == 0u)
    {
        return BMI088_ERR_SPI;
    }
    if (acc_id != BMI088_ACC_CHIP_ID_VALUE)
    {
        return BMI088_ERR_ACC_ID;
    }
    if (gyro_id != BMI088_GYRO_CHIP_ID_VALUE)
    {
        return BMI088_ERR_GYRO_ID;
    }

    //配置加速度计：打开、进正常模式、1600 Hz 采样和滤波、量程
    BMI088_WriteReg(BMI088_CHIP_ACC, BMI088_ACC_PWR_CTRL_REG, BMI088_ACC_ENABLE);
    BMI088_WriteReg(BMI088_CHIP_ACC, BMI088_ACC_PWR_CONF_REG, BMI088_ACC_PWR_ACTIVE);
    BMI088_WriteReg(BMI088_CHIP_ACC, BMI088_ACC_CONF_REG, BMI088_ACC_CONF_1600HZ_NORMAL);
    BMI088_WriteReg(BMI088_CHIP_ACC, BMI088_ACC_RANGE_REG, BMI088_ACC_RANGE_SETTING);
    //配置陀螺仪：正常模式（切功耗模式后也要等 30 ms，4.1.2）、量程、1000 Hz 采样 / 116 Hz 带宽
    BMI088_WriteReg(BMI088_CHIP_GYRO, BMI088_GYRO_LPM1_REG, BMI088_GYRO_NORMAL_MODE);
    HAL_Delay(30u);
    BMI088_WriteReg(BMI088_CHIP_GYRO, BMI088_GYRO_RANGE_REG, BMI088_GYRO_RANGE_SETTING);
    BMI088_WriteReg(BMI088_CHIP_GYRO, BMI088_GYRO_BANDWIDTH_REG, BMI088_GYRO_1000HZ_116HZ);
    //陀螺仪每存好一个新样本，INT3 输出一个 280~400 us 的高电平脉冲（C 板 INT3 接 PC5，F405 板接 PC4）
    BMI088_WriteReg(BMI088_CHIP_GYRO, BMI088_GYRO_INT_IO_CONF_REG, BMI088_GYRO_INT3_PP_HIGH);
    BMI088_WriteReg(BMI088_CHIP_GYRO, BMI088_GYRO_INT_IO_MAP_REG, BMI088_GYRO_DRDY_TO_INT3);
    BMI088_WriteReg(BMI088_CHIP_GYRO, BMI088_GYRO_INT_CTRL_REG, BMI088_GYRO_DRDY_ENABLE);
    if (BMI088_IO_OK == 0u)
    {
        return BMI088_ERR_SPI;
    }
    //回读配置寄存器，确认真的写进去了（掩码只留手册定义了的位）
    if (BMI088_ReadReg(BMI088_CHIP_ACC, BMI088_ACC_CONF_REG) != BMI088_ACC_CONF_1600HZ_NORMAL ||
        (BMI088_ReadReg(BMI088_CHIP_ACC, BMI088_ACC_RANGE_REG) & 0x03u) != BMI088_ACC_RANGE_SETTING ||
        (BMI088_ReadReg(BMI088_CHIP_GYRO, BMI088_GYRO_RANGE_REG) & 0x07u) != BMI088_GYRO_RANGE_SETTING ||
        (BMI088_ReadReg(BMI088_CHIP_GYRO, BMI088_GYRO_BANDWIDTH_REG) & 0x07u) != BMI088_GYRO_1000HZ_116HZ ||
        (BMI088_ReadReg(BMI088_CHIP_GYRO, BMI088_GYRO_INT_CTRL_REG) & 0xC0u) != BMI088_GYRO_DRDY_ENABLE ||
        (BMI088_ReadReg(BMI088_CHIP_GYRO, BMI088_GYRO_INT_IO_CONF_REG) & 0x0Fu) != BMI088_GYRO_INT3_PP_HIGH ||
        (BMI088_ReadReg(BMI088_CHIP_GYRO, BMI088_GYRO_INT_IO_MAP_REG) & 0xA5u) != BMI088_GYRO_DRDY_TO_INT3)
    {
        return (BMI088_IO_OK != 0u) ? BMI088_ERR_CONFIG : BMI088_ERR_SPI;
    }

    BMI088_STATE = BMI088_STATE_IDLE;
    return BMI088_OK;
}

/* 开始一段 DMA 读：进 state、写地址、拉低片选、启动。启动失败就拉高片选、回 IDLE；
   HAL 的 SPI 句柄这时可能已经卡在忙，之后都起不来（见 BMI088_SPI_TxRxCpltCallback 的说明） */
static HAL_StatusTypeDef BMI088_StartRead(BMI088_State_t state, uint8_t chip, uint8_t reg,
                                          volatile uint8_t *rx, uint16_t len)
{
    HAL_StatusTypeDef status;

    BMI088_STATE = state;
    BMI088_TX[0] = (uint8_t)(reg | BMI088_SPI_READ);
    BMI088_Select(chip);
    status = HAL_SPI_TransmitReceive_DMA(BMI088_SPI, BMI088_TX, (uint8_t *)rx, len);
    if (status != HAL_OK)
    {
        BMI088_Deselect();
        BMI088_STATE = BMI088_STATE_IDLE;
    }
    return status;
}

HAL_StatusTypeDef BMI088_StartSample(void)
{
    if (BMI088_STATE != BMI088_STATE_IDLE)
    {
        return HAL_BUSY;
    }
    return BMI088_StartRead(BMI088_STATE_ACC, BMI088_CHIP_ACC, BMI088_ACC_DATA_REG,
                            BMI088_ACC_RX, BMI088_ACC_RX_LEN);
}

uint8_t BMI088_IsSampleReady(void)
{
    return (BMI088_STATE == BMI088_STATE_READY) ? 1u : 0u;
}

static int16_t BMI088_ToInt16(uint8_t lsb, uint8_t msb)
{
    return (int16_t)(((uint16_t)msb << 8u) | lsb);
}

/* READY 期间 StartSample 不启动 DMA，RX 都不会被改，直接从里面解析，不用再拷一份。
   这个样本没读温度的话，TEMP_RX 里是最近一次读到的 */
uint8_t BMI088_GetSample(BMI088_Data_t *out)
{
    int16_t temp_int11;
    uint8_t i;

    if (BMI088_STATE != BMI088_STATE_READY)
    {
        return 0u;
    }

    for (i = 0u; i < 3u; i++)
    {
        out->acc_g[i] = (float)BMI088_ToInt16(BMI088_ACC_RX[2u + 2u * i], BMI088_ACC_RX[3u + 2u * i]) *
                        BMI088_G_PER_LSB;
        out->gyro_dps[i] = (float)BMI088_ToInt16(BMI088_GYRO_RX[1u + 2u * i], BMI088_GYRO_RX[2u + 2u * i]) *
                           BMI088_DPS_PER_LSB;
    }
    //温度（手册 5.3.7）：11 位补码，0.125 ℃/LSB，0 是 23 ℃；TEMP_MSB 为 0x80 是无效值
    if (BMI088_TEMP_RX[2] == 0x80u)
    {
        out->temp_c = NAN;
    }
    else
    {
        temp_int11 = (int16_t)(((uint16_t)BMI088_TEMP_RX[2] << 3u) | (BMI088_TEMP_RX[3] >> 5u));
        if (temp_int11 > 1023)
        {
            temp_int11 -= 2048;
        }
        out->temp_c = ((float)temp_int11 * 0.125f) + 23.0f;
    }

    BMI088_STATE = BMI088_STATE_IDLE;
    return 1u;
}

/* 一段读完接着读下一段：加速度计 → 陀螺仪 →（隔 BMI088_TEMP_EVERY 个样本一次）温度 → READY。
   这里在 RX DMA 的完成中断里，起下一段时上一段 TX DMA 的完成中断必须已经处理完（TX 句柄回到 READY），否则
   HAL_SPI_TransmitReceive_DMA 起完 RX 再起 TX 时返回 HAL_BUSY，F4 HAL 1.8.5 不撤销已经起来的 RX、SPI 句柄留在
   BUSY_TX_RX，复位前不再有样本。TX 完成比 RX 早约两个字节的时间，平时先处理；两路 DMA 中断同级时，更高优先级的
   中断（CAN 接收）把两个都拖住，出来后 NVIC 先处理中断号小的 RX。所以 .ioc 里 SPI1_TX 的 DMA 中断要比 SPI1_RX 的高（见 README） */
void BMI088_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi != BMI088_SPI)
    {
        return;
    }

    BMI088_Deselect();
    if (BMI088_STATE == BMI088_STATE_ACC)
    {
        (void)BMI088_StartRead(BMI088_STATE_GYRO, BMI088_CHIP_GYRO, BMI088_GYRO_DATA_REG,
                               BMI088_GYRO_RX, BMI088_GYRO_RX_LEN);
    }
    else if (BMI088_STATE == BMI088_STATE_GYRO)
    {
        if (BMI088_TEMP_SKIP == 0u)
        {
            (void)BMI088_StartRead(BMI088_STATE_TEMP, BMI088_CHIP_ACC, BMI088_ACC_TEMP_REG,
                                   BMI088_TEMP_RX, BMI088_TEMP_RX_LEN);
        }
        else
        {
            BMI088_TEMP_SKIP--;
            BMI088_STATE = BMI088_STATE_READY;
        }
    }
    else if (BMI088_STATE == BMI088_STATE_TEMP)
    {
        BMI088_TEMP_SKIP = BMI088_TEMP_EVERY - 1u;
        BMI088_STATE = BMI088_STATE_READY;
    }
}

void BMI088_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi == BMI088_SPI)
    {
        BMI088_Deselect();
        BMI088_STATE = BMI088_STATE_IDLE;
    }
}
