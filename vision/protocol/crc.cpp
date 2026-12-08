/*
 * CRC 校验实现，逐位计算，不使用查表
 * 单帧不超过 57 字节，计算开销可以忽略
 */

/* Includes ---------------------------------------------------------------------- */
#include "protocol/crc.hpp"

namespace vision
{
/* Private define ---------------------------------------------------------------- */
namespace
{
/* 参数来源：下位机固件 User/component/crc8.h、crc16.h 的头部说明 */
constexpr uint8_t kCrc8Poly = 0x31;           /* CRC8 多项式 */
constexpr uint8_t kCrc8Init = 0xFF;           /* CRC8 初值 */
constexpr uint16_t kCrc16PolyReflected = 0x8408;  /* CRC16 反射多项式 */
constexpr uint16_t kCrc16Init = 0xFFFF;       /* CRC16 初值 */
}  // namespace

/* Exported functions ------------------------------------------------------------ */
uint8_t Crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = kCrc8Init;
    for (size_t i = 0; i < len; ++i)
    {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit)
        {
            if ((crc & 0x80) != 0)
            {
                crc = static_cast<uint8_t>((crc << 1) ^ kCrc8Poly);
            }
            else
            {
                crc = static_cast<uint8_t>(crc << 1);
            }
        }
    }
    return crc;
}

uint16_t Crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = kCrc16Init;
    for (size_t i = 0; i < len; ++i)
    {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit)
        {
            crc = ((crc & 0x0001) != 0) ? static_cast<uint16_t>((crc >> 1) ^ kCrc16PolyReflected) : static_cast<uint16_t>(crc >> 1);
        }
    }
    return crc;
}
}  // namespace vision
