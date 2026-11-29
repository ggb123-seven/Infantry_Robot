/*
 * DJI 风格二进制帧编解码实现
 *
 * 帧头由 SOF、载荷长度、序号与 CRC8 组成，接收侧靠 CRC8 定位帧起点、靠 CRC16 判定整帧有效
 * 任一校验失败只丢弃一个字节并继续扫描，保证半帧、粘包与垃圾数据后都能自行回到同步状态
 */

/* Includes ----------------------------------------------------------------- */
#include "component/frame_protocol.h"

#include <string.h>

#include "component/crc16.h"
#include "component/crc8.h"

/* Private define ----------------------------------------------------------- */
/* 长度字段相对帧头的偏移，单位：字节 */
#define FRAME_PROTOCOL_LEN_OFFSET (1U)

/* 命令号相对帧头的偏移，单位：字节 */
#define FRAME_PROTOCOL_CMD_OFFSET (5U)

/* 载荷相对帧头的偏移，单位：字节 */
#define FRAME_PROTOCOL_PAYLOAD_OFFSET (7U)

/* Private function --------------------------------------------------------- */
static uint16_t FrameProtocol_ReadPayloadLen(const uint8_t *buffer);
static uint16_t FrameProtocol_WriteHeader(uint16_t cmd_id, uint16_t payload_len, uint8_t seq, uint8_t *out);
static void FrameProtocol_DropFirstByte(FrameProtocol_Parser_t *parser);

/* Exported functions ------------------------------------------------------- */
/**
 * @brief 初始化解析器状态
 *
 * @param parser 解析器实例
 * @return 无返回值
 */
void FrameProtocol_ParserInit(FrameProtocol_Parser_t *parser)
{
    memset(parser, 0, sizeof(*parser));
}

/**
 * @brief 向解析器喂入一个字节
 *
 * @param parser 解析器实例
 * @param byte 新到字节
 * @param frame 解析出完整帧时写出
 * @return uint8_t 解析出一帧返回 1，否则返回 0
 */
uint8_t FrameProtocol_Feed(FrameProtocol_Parser_t *parser, uint8_t byte, FrameProtocol_Frame_t *frame)
{
    /* 不在帧内时只接受帧起始字节，其余直接丢弃 */
    if ((parser->length == 0U) && (byte != FRAME_PROTOCOL_SOF))
    {
        return 0U;
    }

    parser->buffer[parser->length] = byte;
    parser->length++;

    /* 帧头未收满时先读长度字段，判断后续需要等待多少字节 */
    if (parser->length < FRAME_PROTOCOL_HEADER_LEN)
    {
        return 0U;
    }

    const uint16_t payload_len = FrameProtocol_ReadPayloadLen(parser->buffer);
    if (payload_len > FRAME_PROTOCOL_MAX_PAYLOAD)
    {
        /* 长度字段非法说明当前起点不是真帧头，丢弃一个字节重新扫描 */
        parser->error_count++;
        FrameProtocol_DropFirstByte(parser);
        return 0U;
    }

    const uint16_t total_len = (uint16_t)(FRAME_PROTOCOL_HEADER_LEN + FRAME_PROTOCOL_CMD_LEN + payload_len +
                                          FRAME_PROTOCOL_TAIL_LEN);
    if (parser->length < total_len)
    {
        return 0U;
    }

    /* 帧头 CRC8 与整帧 CRC16 都通过才认为收到有效帧 */
    if ((CRC8_Calc(parser->buffer, FRAME_PROTOCOL_HEADER_LEN - 1U) != parser->buffer[FRAME_PROTOCOL_HEADER_LEN - 1U]) ||
        (CRC16_Verify(parser->buffer, total_len) == false))
    {
        parser->error_count++;
        FrameProtocol_DropFirstByte(parser);
        return 0U;
    }

    frame->cmd_id = (uint16_t)((uint16_t)parser->buffer[FRAME_PROTOCOL_CMD_OFFSET] |
                               ((uint16_t)parser->buffer[FRAME_PROTOCOL_CMD_OFFSET + 1U] << 8U));
    frame->seq = parser->buffer[3];
    frame->payload_len = payload_len;
    frame->payload = &parser->buffer[FRAME_PROTOCOL_PAYLOAD_OFFSET];

    parser->length = 0U;
    parser->frame_count++;
    return 1U;
}

/**
 * @brief 打包一帧
 *
 * @param cmd_id 命令号
 * @param payload 载荷首地址，载荷长度为 0 时可为空
 * @param payload_len 载荷字节数，不得超过 FRAME_PROTOCOL_MAX_PAYLOAD
 * @param seq 序号，每帧递增
 * @param out 输出缓冲首地址
 * @param capacity 输出缓冲容量，单位：字节
 * @return uint16_t 成功返回整帧字节数，参数非法或容量不足返回 0
 */
uint16_t FrameProtocol_Pack(uint16_t cmd_id, const uint8_t *payload, uint16_t payload_len, uint8_t seq, uint8_t *out,
                            uint16_t capacity)
{
    if ((payload_len > FRAME_PROTOCOL_MAX_PAYLOAD) || ((payload_len > 0U) && (payload == NULL)))
    {
        return 0U;
    }

    const uint16_t total_len = (uint16_t)(FRAME_PROTOCOL_HEADER_LEN + FRAME_PROTOCOL_CMD_LEN + payload_len +
                                          FRAME_PROTOCOL_TAIL_LEN);
    if (capacity < total_len)
    {
        return 0U;
    }

    /* 帧头与命令号 */
    (void)FrameProtocol_WriteHeader(cmd_id, payload_len, seq, out);
    if (payload_len > 0U)
    {
        memcpy(&out[FRAME_PROTOCOL_PAYLOAD_OFFSET], payload, payload_len);
    }

    /* 整帧 CRC16，覆盖帧头到载荷末尾，帧尾两字节按小端写入 */
    const uint16_t crc = CRC16_Calc(out, (size_t)(total_len - FRAME_PROTOCOL_TAIL_LEN), CRC16_INIT);
    out[total_len - 2U] = (uint8_t)(crc & 0xFFU);
    out[total_len - 1U] = (uint8_t)(crc >> 8U);
    return total_len;
}

/* Private function --------------------------------------------------------- */
/**
 * @brief 从帧缓存读取长度字段
 *
 * @param buffer 帧缓存首地址
 * @return uint16_t 载荷字节数
 */
static uint16_t FrameProtocol_ReadPayloadLen(const uint8_t *buffer)
{
    return (uint16_t)((uint16_t)buffer[FRAME_PROTOCOL_LEN_OFFSET] |
                      ((uint16_t)buffer[FRAME_PROTOCOL_LEN_OFFSET + 1U] << 8U));
}

/**
 * @brief 写入帧头前 7 字节，即 SOF、长度、序号、CRC8 与命令号
 *
 * @param cmd_id 命令号
 * @param payload_len 载荷字节数
 * @param seq 序号
 * @param out 输出缓冲首地址
 * @return uint16_t 帧头字节数
 */
static uint16_t FrameProtocol_WriteHeader(uint16_t cmd_id, uint16_t payload_len, uint8_t seq, uint8_t *out)
{
    out[0] = FRAME_PROTOCOL_SOF;
    out[FRAME_PROTOCOL_LEN_OFFSET] = (uint8_t)(payload_len & 0xFFU);
    out[FRAME_PROTOCOL_LEN_OFFSET + 1U] = (uint8_t)(payload_len >> 8U);
    out[3] = seq;
    out[4] = CRC8_Calc(out, FRAME_PROTOCOL_HEADER_LEN - 1U);
    out[FRAME_PROTOCOL_CMD_OFFSET] = (uint8_t)(cmd_id & 0xFFU);
    out[FRAME_PROTOCOL_CMD_OFFSET + 1U] = (uint8_t)(cmd_id >> 8U);
    return (uint16_t)(FRAME_PROTOCOL_CMD_OFFSET + 2U);
}

/**
 * @brief 丢弃缓存中的第一个字节并前移剩余数据，用于校验失败后重新同步
 *
 * @param parser 解析器实例
 * @return 无返回值
 */
static void FrameProtocol_DropFirstByte(FrameProtocol_Parser_t *parser)
{
    if (parser->length == 0U)
    {
        return;
    }

    parser->length--;
    if (parser->length > 0U)
    {
        memmove(&parser->buffer[0], &parser->buffer[1], parser->length);
    }
}
