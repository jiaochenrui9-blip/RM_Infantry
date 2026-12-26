#include "ina228.h"

#include "meter_config.h"

#define INA228_REG_CONFIG          0x00U
#define INA228_REG_ADC_CONFIG      0x01U
#define INA228_REG_VSHUNT          0x04U
#define INA228_REG_VBUS            0x05U
#define INA228_REG_DIAG_ALRT       0x0BU

#define INA228_DIAG_CNVR           0x4000U      /* 转换完成时拉 ALERT */

#define INA228_VSHUNT_LSB_V        312.5e-9f    /* ADCRANGE = 0，±163.84 mV */
#define INA228_VBUS_LSB_V          195.3125e-6f

static HAL_StatusTypeDef INA228_Write(I2C_HandleTypeDef *hi2c, uint8_t reg, uint16_t value)
{
    uint8_t data[2] = {(uint8_t)(value >> 8), (uint8_t)value};

    return HAL_I2C_Mem_Write(hi2c, INA228_ADDRESS << 1, reg, I2C_MEMADD_SIZE_8BIT,
                             data, sizeof(data), INA228_I2C_TIMEOUT_MS);
}

static HAL_StatusTypeDef INA228_ReadBytes(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t *data, uint16_t length)
{
    return HAL_I2C_Mem_Read(hi2c, INA228_ADDRESS << 1, reg, I2C_MEMADD_SIZE_8BIT,
                            data, length, INA228_I2C_TIMEOUT_MS);
}

/* VSHUNT、VBUS 是 24 位寄存器，20 位结果在 bit23~4，补码（VBUS 恒为正） */
static int32_t INA228_Decode20(const uint8_t data[3])
{
    int32_t value = ((int32_t)data[0] << 12) | ((int32_t)data[1] << 4) | (data[2] >> 4);

    return ((value & 0x80000) != 0) ? (value - 0x100000) : value;
}

HAL_StatusTypeDef INA228_Init(I2C_HandleTypeDef *hi2c)
{
    HAL_StatusTypeDef status;

    status = INA228_Write(hi2c, INA228_REG_CONFIG, 0x0000U);    /* ADCRANGE = 0 */
    if (status == HAL_OK)
    {
        status = INA228_Write(hi2c, INA228_REG_DIAG_ALRT, INA228_DIAG_CNVR);
    }
    if (status == HAL_OK)
    {
        /* 写 ADC_CONFIG 会重新开始转换，放最后 */
        status = INA228_Write(hi2c, INA228_REG_ADC_CONFIG, INA228_ADC_CONFIG_VALUE);
    }
    return status;
}

HAL_StatusTypeDef INA228_Read(I2C_HandleTypeDef *hi2c, float *voltage_v, float *current_a)
{
    uint8_t diag[2];
    uint8_t shunt[3];
    uint8_t bus[3];
    HAL_StatusTypeDef status;

    /* 读 DIAG_ALRT 清转换完成标志。透明模式下 ALERT 是给一个脉冲还是保持到读走，手册文字没写清
       （图 7-6 画的是脉冲）；每个窗口读一次，两种情况下一个窗口都有下降沿 */
    status = INA228_ReadBytes(hi2c, INA228_REG_DIAG_ALRT, diag, sizeof(diag));
    if (status == HAL_OK)
    {
        status = INA228_ReadBytes(hi2c, INA228_REG_VSHUNT, shunt, sizeof(shunt));
    }
    if (status == HAL_OK)
    {
        status = INA228_ReadBytes(hi2c, INA228_REG_VBUS, bus, sizeof(bus));
    }
    if (status == HAL_OK)
    {
        *voltage_v = (float)INA228_Decode20(bus) * INA228_VBUS_LSB_V;
        *current_a = (float)INA228_Decode20(shunt) * (INA228_VSHUNT_LSB_V / INA228_SHUNT_OHM);
    }
    return status;
}
