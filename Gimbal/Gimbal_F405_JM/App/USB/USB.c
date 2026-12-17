#include "USB.h"

#include "vofa.h"

#define USB_GYRO_PERIOD_MS 20U

static uint32_t last_usb_tick;

void Usb_SendGyro(const InsFeedback_t *imu)
{
    uint32_t now = HAL_GetTick();
    uint32_t primask;

    if ((imu->valid == 0U) || (now - last_usb_tick < USB_GYRO_PERIOD_MS))
    {
        return;
    }
    last_usb_tick = now;

    /* 防止 USB 中断在检查端点到提交发送之间复位设备。忙时跳过本帧。 */
    primask = __get_PRIMASK();
    __disable_irq();
    (void)Vofa_Send(&imu->yaw_rate_dps, 1U);
    __set_PRIMASK(primask);
}
