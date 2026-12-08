/*
 * CRC 校验，参数与下位机固件 User/component/crc8.c、crc16.c 保持一致
 * CRC8 只用于帧头，CRC16 覆盖从帧头到载荷末尾的整帧
 * 参数以固件源码为准，上机抓包后必须再核对一次
 */

#pragma once

/* Includes ---------------------------------------------------------------------- */
#include <cstddef>
#include <cstdint>

namespace vision
{
/* Exported functions ------------------------------------------------------------ */
/**
 * @brief 计算 CRC8 校验值，poly 0x31，init 0xFF，不反射，xorout 0x00
 *
 * @param data 待校验数据
 * @param len 数据长度，单位：字节
 * @return uint8_t CRC8 结果
 */
uint8_t Crc8(const uint8_t *data, size_t len);

/**
 * @brief 计算 CRC16 校验值，MCRF4XX，反射 poly 0x8408，init 0xFFFF，xorout 0x00
 *
 * @param data 待校验数据
 * @param len 数据长度，单位：字节
 * @return uint16_t CRC16 结果
 */
uint16_t Crc16(const uint8_t *data, size_t len);
}  // namespace vision
