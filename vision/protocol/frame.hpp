/*
 * 二进制帧编解码，格式与下位机 User/component/frame_protocol.c 一致
 * 帧结构：SOF + LEN(2) + SEQ + CRC8 + CMD(2) + PAYLOAD + CRC16(2)，多字节字段均为小端
 * 只做字节与帧之间的转换，不触碰串口，可脱机测试
 */

#pragma once

/* Includes ---------------------------------------------------------------------- */
#include <cstddef>
#include <cstdint>
#include <vector>

namespace vision
{
constexpr uint8_t kFrameSof = 0xA5;                                  /* 帧起始字节 */
constexpr size_t kFrameHeaderSize = 5;                               /* 帧头长度，单位：字节 */
constexpr size_t kFrameOverhead = 9;                                 /* 固定开销，单位：字节 */
constexpr size_t kFrameMaxPayload = 48;                              /* 载荷上限，单位：字节 */
constexpr size_t kFrameMaxSize = kFrameOverhead + kFrameMaxPayload;  /* 整帧上限，单位：字节 */

struct Frame
{
    uint16_t cmd;                  /* 命令号 */
    uint8_t seq;                   /* 发送方序号 */
    std::vector<uint8_t> payload;  /* 载荷 */
};

struct ParserStats
{
    uint64_t frames_ok;      /* 解析成功的帧数 */
    uint64_t len_errors;     /* LEN 超限次数 */
    uint64_t crc8_errors;    /* 帧头 CRC8 失败次数 */
    uint64_t crc16_errors;   /* 整帧 CRC16 失败次数 */
    uint64_t dropped_bytes;  /* 丢弃的字节数，单位：字节 */
};

/* Exported functions ------------------------------------------------------------ */
/**
 * @brief 把一帧编码为字节流
 *
 * @param cmd 命令号
 * @param seq 帧序号
 * @param payload 载荷首地址
 * @param len 载荷长度，单位：字节
 * @param out 输出缓冲区，容量不小于 kFrameMaxSize
 * @return size_t 整帧长度，单位：字节
 */
size_t EncodeFrame(uint16_t cmd, uint8_t seq, const uint8_t *payload, size_t len, uint8_t *out);

/* 流式帧解析器，重同步规则与固件一致 */
class FrameParser
{
public:
    /**
     * @brief 送入新收到的字节，取出其中完整有效的帧
     *
     * @param data 新收到的字节
     * @param len 字节数，单位：字节
     * @param frames 输出帧列表，解析出的帧追加在末尾
     * @return 无返回值
     */
    void Feed(const uint8_t *data, size_t len, std::vector<Frame> &frames);

    /**
     * @brief 丢弃缓存的半帧，链路重连时调用，统计计数保留
     *
     * @return 无返回值
     */
    void Reset();

    /**
     * @brief 获取解析统计
     *
     * @return const ParserStats & 解析统计
     */
    const ParserStats &Stats() const;

private:
    std::vector<uint8_t> buffer_;  /* 尚未处理完的字节缓存 */
    ParserStats stats_{};          /* 解析统计 */
};
}  // namespace vision
