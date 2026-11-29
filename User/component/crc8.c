/*
 * CRC-8 校验实现
 *
 * 逐位计算，帧头只有 4 字节，查表收益不足，保持代码体积最小
 */

/* Includes ----------------------------------------------------------------- */
#include "component/crc8.h"

/* Private define ----------------------------------------------------------- */
/* 生成多项式，省略最高位，单位：无 */
#define CRC8_POLYNOMIAL (0x31U)

/* Private function --------------------------------------------------------- */
static uint8_t CRC8_Byte(uint8_t crc, uint8_t data);

/* Exported functions ------------------------------------------------------- */
/**
 * @brief 计算 CRC-8 校验值
 *
 * @param data 数据首地址
 * @param length 数据字节数
 * @return uint8_t 校验结果
 */
uint8_t CRC8_Calc(const uint8_t *data, size_t length)
{
    uint8_t crc = CRC8_INIT;
    for (size_t index = 0U; index < length; index++)
    {
        crc = CRC8_Byte(crc, data[index]);
    }
    return crc;
}

/* Private function --------------------------------------------------------- */
/**
 * @brief 计算单个字节的 CRC-8
 *
 * @param crc 进入本字节前的校验值
 * @param data 待计算的字节
 * @return uint8_t 本字节计算后的校验值
 */
static uint8_t CRC8_Byte(uint8_t crc, uint8_t data)
{
    crc ^= data;
    for (uint8_t bit = 0U; bit < 8U; bit++)
    {
        /* 最高位为 1 时异或多项式，否则只左移 */
        if ((crc & 0x80U) != 0U)
        {
            crc = (uint8_t)((crc << 1U) ^ CRC8_POLYNOMIAL);
        }
        else
        {
            crc = (uint8_t)(crc << 1U);
        }
    }
    return crc;
}
