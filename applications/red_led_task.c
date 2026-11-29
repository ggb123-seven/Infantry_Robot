
#include "red_led_task.h"

#include "cmsis_os2.h"
#include "main.h"
#include "usb_device.h"


/**
  * @brief          red led task
  * @param[in]      argument: NULL
  * @retval         none
  */
/**
  * @brief          红灯任务
  * @param[in]      argument: NULL
  * @retval         none
  */
void red_led_task(void *argument)
{
    /* CubeMX 生成的 weak 默认实现已被本文件覆盖，USB 设备初始化必须在此重新调用 */
    MX_USB_DEVICE_Init();

    while(1)
    {
        HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_SET);
        osDelay(500);
        HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_RESET);
        osDelay(500);
        HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_RESET);
        osDelay(500);

    }
}
