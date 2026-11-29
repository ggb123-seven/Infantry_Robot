/*
 * DJI 风格二进制帧编解码
 *
 * 帧格式与 DJI 裁判系统串口协议一致：SOF 0xA5、载荷长度、序号、帧头 CRC8、命令号、CRC16
 * 只做字节流编解码，不含任何业务字段、不访问外设，接收侧自行处理重同步
 */

#pragma once

#ifdef __cplusplus
extern "C"
{
#endif

/* Includes ----------------------------------------------------------------- */
#include <stdint.h>

/* Exported constants ------------------------------------------------------- */
/* 帧起始字节 */
#define FRAME_PROTOCOL_SOF (0xA5U)

/* 帧头字节数：SOF、长度两字节、序号、帧头 CRC8 */
#define FRAME_PROTOCOL_HEADER_LEN (5U)

/* 帧尾字节数：整帧 CRC16 */
#define FRAME_PROTOCOL_TAIL_LEN (2U)

/* 命令号字节数，位于帧头之后、载荷之前 */
#define FRAME_PROTOCOL_CMD_LEN (2U)

/* 载荷长度上限，受单次 USB 全速传输 64 字节约束，取值需保证整帧不超过 57 字节 */
#define FRAME_PROTOCOL_MAX_PAYLOAD (48U)

/* 整帧长度上限与空载荷帧长度，单位：字节 */
#define FRAME_PROTOCOL_MAX_LEN \
    (FRAME_PROTOCOL_HEADER_LEN + FRAME_PROTOCOL_CMD_LEN + FRAME_PROTOCOL_MAX_PAYLOAD + FRAME_PROTOCOL_TAIL_LEN)
#define FRAME_PROTOCOL_MIN_LEN (FRAME_PROTOCOL_HEADER_LEN + FRAME_PROTOCOL_CMD_LEN + FRAME_PROTOCOL_TAIL_LEN)

/*
 * 长度字段语义说明：本项目按 RMU 2026 通信协议 V1.2.0 的定义，长度字段只表示载荷字节数，
 * 整帧长度等于帧头长度加载荷长度再加帧尾长度。若将来接入官方裁判系统且实测不一致，
 * 只需修改 FrameProtocol_Pack 与 FrameProtocol_Feed 中对长度字段的两处解释
 */

/* Exported types ----------------------------------------------------------- */
/*
 * 解析出的一帧
 * payload 指向解析器内部缓冲，下一次调用 FrameProtocol_Feed 后失效，调用方需在本次调用内取走数据
 */
typedef struct
{
    uint16_t cmd_id;         /* 命令号 */
    uint8_t seq;             /* 发送方序号 */
    uint16_t payload_len;    /* 载荷字节数 */
    const uint8_t *payload;  /* 载荷首地址 */
} FrameProtocol_Frame_t;

/* 字节流解析器，缓存半帧并统计收发质量 */
typedef struct
{
    uint8_t buffer[FRAME_PROTOCOL_MAX_LEN]; /* 半帧缓存 */
    uint16_t length;                        /* 已缓存字节数 */
    uint32_t frame_count;                   /* 校验通过帧计数 */
    uint32_t error_count;                   /* 丢弃字节与校验失败计数 */
} FrameProtocol_Parser_t;

/* Exported functions ------------------------------------------------------- */
/**
 * @brief 初始化解析器状态
 *
 * @param parser 解析器实例
 * @return 无返回值
 */
void FrameProtocol_ParserInit(FrameProtocol_Parser_t *parser);

/**
 * @brief 向解析器喂入一个字节
 *
 * @param parser 解析器实例
 * @param byte 新到字节
 * @param frame 解析出完整帧时写出
 * @return uint8_t 解析出一帧返回 1，否则返回 0
 */
uint8_t FrameProtocol_Feed(FrameProtocol_Parser_t *parser, uint8_t byte, FrameProtocol_Frame_t *frame);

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
                            uint16_t capacity);

#ifdef __cplusplus
}
#endif
