/*
 * 虚拟串口板级实现
 *
 * 接收侧由 USB 中断写入 usb_rx_buf 并置位任务标志，任务消费后重新挂载端点
 * 发送侧经 USB 库常驻缓冲提交，端点忙时最多重试 3 次，避免控制台长时间阻塞
 */

/* Includes ----------------------------------------------------------------- */
#include "bsp/usb.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "bsp/time.h"
#include "usbd_cdc_if.h"

/* Private define ----------------------------------------------------------- */
/* 发送端点忙时的重试次数与间隔，单位：次、ms */
#define BSP_USB_TX_RETRY (3U)
#define BSP_USB_TX_RETRY_DELAY_MS (10U)

/* Exported variables ------------------------------------------------------- */
/* 必须显式初始化，USB 中断可能在任务启动前触发 */
osThreadId_t gbsp_usb_alert = NULL;
volatile uint16_t usb_rx_len = 0U;
uint8_t usb_rx_buf[BSP_USB_MAX_RX_LEN];
uint8_t usb_tx_buf[BSP_USB_MAX_TX_LEN];

/* Private function --------------------------------------------------------- */
static int8_t BSP_USB_Transmit(const uint8_t *buffer, uint16_t length);

/* Exported functions ------------------------------------------------------- */
/**
 * @brief 绑定接收任务并挂载 USB 接收端点
 *
 * @param alert 收到数据时置位的任务句柄
 * @return int8_t 成功返回 BSP_OK，任务句柄为空返回 BSP_ERR_NULL
 */
int8_t BSP_USB_ReadyReceive(osThreadId_t alert)
{
    if (alert == NULL)
    {
        return BSP_ERR_NULL;
    }

    gbsp_usb_alert = alert;
    CDC_ReadyReceive();
    return BSP_OK;
}

/**
 * @brief 取走最近一包接收数据
 *
 * @param buffer 复制目标首地址
 * @param capacity 复制目标容量，单位：字节
 * @return uint16_t 实际复制字节数，没有数据返回 0
 */
uint16_t BSP_USB_ReadPacket(uint8_t *buffer, uint16_t capacity)
{
    /* 中断可能随时刷新长度，先取本地副本再复制，避免读到半包 */
    uint16_t length = usb_rx_len;
    if (length > capacity)
    {
        length = capacity;
    }

    if (length > 0U)
    {
        memcpy(buffer, usb_rx_buf, length);
    }
    usb_rx_len = 0U;
    return length;
}

/**
 * @brief 原样发送一段二进制数据
 *
 * @param buffer 待发送数据首地址
 * @param length 待发送字节数
 * @return int8_t 成功返回 BSP_OK，USB 未枚举返回 BSP_ERR_NO_DEV，端点持续忙返回 BSP_ERR
 */
int8_t BSP_USB_Write(const uint8_t *buffer, uint16_t length)
{
    return BSP_USB_Transmit(buffer, length);
}

/**
 * @brief 格式化字符串并通过虚拟串口发送
 *
 * @param format 格式化字符串，不支持浮点转换
 * @param ... 格式化参数
 * @return int8_t 成功返回 BSP_OK，格式化失败或端点持续忙返回负值
 */
int8_t BSP_USB_Printf(const char *format, ...)
{
    va_list arguments;
    va_start(arguments, format);
    const int length = vsnprintf((char *)usb_tx_buf, BSP_USB_MAX_TX_LEN, format, arguments);
    va_end(arguments);

    if (length <= 0)
    {
        return BSP_ERR_NULL;
    }

    /* vsnprintf 返回所需长度，超出缓冲时按写入上限截断发送 */
    const uint16_t send_length = (length < (int)BSP_USB_MAX_TX_LEN) ? (uint16_t)length
                                                                   : (uint16_t)(BSP_USB_MAX_TX_LEN - 1U);
    return BSP_USB_Transmit(usb_tx_buf, send_length);
}

/* Private function --------------------------------------------------------- */
/**
 * @brief 提交一帧数据到 USB 发送端点
 *
 * @param buffer 待发送数据首地址
 * @param length 待发送字节数
 * @return int8_t 成功返回 BSP_OK，USB 未枚举返回 BSP_ERR_NO_DEV，端点持续忙返回 BSP_ERR
 */
static int8_t BSP_USB_Transmit(const uint8_t *buffer, uint16_t length)
{
    /* 端点忙说明上一帧仍在传输，短暂等待后重试 */
    for (uint8_t retry = 0U; retry < BSP_USB_TX_RETRY; retry++)
    {
        const uint8_t result = CDC_Transmit_FS((uint8_t *)buffer, length);
        if (result == USBD_OK)
        {
            return BSP_OK;
        }
        if (result != USBD_BUSY)
        {
            return BSP_ERR_NO_DEV;
        }
        (void)BSP_TIME_Delay(BSP_USB_TX_RETRY_DELAY_MS);
    }
    return BSP_ERR;
}
