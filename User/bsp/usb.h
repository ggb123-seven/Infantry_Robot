/*
 * 虚拟串口板级接口
 *
 * 接收端点由 USB 库直写 usb_rx_buf，收到一包后置位任务标志
 * 发送在任务上下文提交，端点忙时短暂重试，控制台输出走同一端点
 */

#pragma once

#ifdef __cplusplus
extern "C"
{
#endif

/* Includes ----------------------------------------------------------------- */
#include <cmsis_os2.h>
#include <stdint.h>

#include "bsp/bsp.h"

/* Exported constants ------------------------------------------------------- */
/* 接收缓冲容量，须大于等于单个 USB 全速端点长度，单位：字节 */
#define BSP_USB_MAX_RX_LEN (128U)

/* 发送缓冲容量，即控制台单次输出上限，单位：字节 */
#define BSP_USB_MAX_TX_LEN (1024U)

/* Exported variables ------------------------------------------------------- */
extern osThreadId_t gbsp_usb_alert;            /* 暴露给 USB 库，收到数据时唤醒的接收任务 */
extern volatile uint16_t usb_rx_len;           /* 暴露给 USB 库，最近一包实际收到的字节数 */
extern uint8_t usb_rx_buf[BSP_USB_MAX_RX_LEN]; /* 暴露给 USB 库，接收端点直写缓冲 */
extern uint8_t usb_tx_buf[BSP_USB_MAX_TX_LEN]; /* 控制台格式化后的待发送数据 */

/* Exported functions ------------------------------------------------------- */
/**
 * @brief 绑定接收任务并挂载 USB 接收端点
 *
 * @param alert 收到数据时置位的任务句柄，取自当前任务
 * @return int8_t 成功返回 BSP_OK，任务句柄为空返回 BSP_ERR_NULL
 */
int8_t BSP_USB_ReadyReceive(osThreadId_t alert);

/**
 * @brief 取走最近一包接收数据
 *
 * @param buffer 复制目标首地址
 * @param capacity 复制目标容量，单位：字节
 * @return uint16_t 实际复制字节数，没有数据返回 0
 */
uint16_t BSP_USB_ReadPacket(uint8_t *buffer, uint16_t capacity);

/**
 * @brief 原样发送一段二进制数据
 *
 * @param buffer 待发送数据首地址
 * @param length 待发送字节数
 * @return int8_t 成功返回 BSP_OK，USB 未枚举返回 BSP_ERR_NO_DEV，端点持续忙返回 BSP_ERR
 */
int8_t BSP_USB_Write(const uint8_t *buffer, uint16_t length);

/**
 * @brief 格式化字符串并通过虚拟串口发送
 *
 * @param format 格式化字符串，不支持浮点转换
 * @param ... 格式化参数
 * @return int8_t 成功返回 BSP_OK，格式化失败或端点持续忙返回负值
 */
int8_t BSP_USB_Printf(const char *format, ...);

#ifdef __cplusplus
}
#endif
