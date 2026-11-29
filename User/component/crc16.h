/*
 * CRC-16 校验
 *
 * 参数等价于 CRC-16/MCRF4XX：poly 0x1021（反射实现 0x8408）、init 0xFFFF、refin/refout 为真、xorout 0x0000
 * 帧尾两字节按小端存放校验值，上位机实现必须使用同一组参数
 */

#pragma once

#ifdef __cplusplus
extern "C"
{
#endif

/* Includes ----------------------------------------------------------------- */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Exported constants ------------------------------------------------------- */
/* 校验初值，收发两侧必须一致 */
#define CRC16_INIT (0xFFFFU)

/* Exported functions ------------------------------------------------------- */
/**
 * @brief 计算 CRC-16 校验值
 *
 * @param data 数据首地址
 * @param length 数据字节数
 * @param crc 校验初值
 * @return uint16_t 校验结果
 */
uint16_t CRC16_Calc(const uint8_t *data, size_t length, uint16_t crc);

/**
 * @brief 校验整帧，帧尾两字节为前置数据的 CRC-16
 *
 * @param data 整帧首地址
 * @param length 整帧字节数
 * @return bool 校验一致时返回 true，长度不足或校验不符时返回 false
 */
bool CRC16_Verify(const uint8_t *data, size_t length);

#ifdef __cplusplus
}
#endif
