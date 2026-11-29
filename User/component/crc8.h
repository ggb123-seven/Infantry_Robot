/*
 * CRC-8 校验
 *
 * 参数与 DJI 裁判系统帧头校验一致：poly 0x31，init 0xFF，不反射，xorout 0x00
 * 只用于二进制帧的 4 字节帧头，业务数据仍使用 CRC16
 */

#pragma once

#ifdef __cplusplus
extern "C"
{
#endif

/* Includes ----------------------------------------------------------------- */
#include <stddef.h>
#include <stdint.h>

/* Exported constants ------------------------------------------------------- */
/* 校验初值，收发两侧必须一致 */
#define CRC8_INIT (0xFFU)

/* Exported functions ------------------------------------------------------- */
/**
 * @brief 计算 CRC-8 校验值
 *
 * @param data 数据首地址
 * @param length 数据字节数
 * @return uint8_t 校验结果
 */
uint8_t CRC8_Calc(const uint8_t *data, size_t length);

#ifdef __cplusplus
}
#endif
