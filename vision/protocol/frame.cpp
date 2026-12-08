/*
 * 帧编解码实现，解析流程与固件一致
 * 丢弃帧外字节；LEN 超限或校验失败时只丢弃首字节，再从下一个字节继续扫描
 */

/* Includes ---------------------------------------------------------------------- */
#include "protocol/frame.hpp"

#include <cstddef>
#include <cstring>
#include <utility>

#include "protocol/crc.hpp"

namespace vision
{
/* Private define ---------------------------------------------------------------- */
namespace
{
constexpr size_t kCrcHeaderSpan = 4;  /* CRC8 覆盖的帧头字节数，单位：字节 */
constexpr size_t kCmdOffset = 5;      /* CMD 在帧内的偏移，单位：字节 */
constexpr size_t kPayloadOffset = 7;  /* 载荷在帧内的偏移，单位：字节 */
}  // namespace

/* Exported functions ------------------------------------------------------------ */
size_t EncodeFrame(uint16_t cmd, uint8_t seq, const uint8_t *payload, size_t len, uint8_t *out)
{
    /* 帧头：SOF、LEN、SEQ 以及对前 4 字节的 CRC8 */
    out[0] = kFrameSof;
    out[1] = static_cast<uint8_t>(len & 0xFF);
    out[2] = static_cast<uint8_t>((len >> 8) & 0xFF);
    out[3] = seq;
    out[4] = Crc8(out, kCrcHeaderSpan);

    /* 帧体：CMD 与载荷 */
    out[kCmdOffset] = static_cast<uint8_t>(cmd & 0xFF);
    out[kCmdOffset + 1] = static_cast<uint8_t>(cmd >> 8);
    std::memcpy(out + kPayloadOffset, payload, len);

    /* 帧尾：对帧头到载荷末尾计算 CRC16，小端写入 */
    const size_t crc_pos = kPayloadOffset + len;
    const uint16_t crc = Crc16(out, crc_pos);
    out[crc_pos] = static_cast<uint8_t>(crc & 0xFF);
    out[crc_pos + 1] = static_cast<uint8_t>(crc >> 8);
    return crc_pos + 2;
}

void FrameParser::Feed(const uint8_t *data, size_t len, std::vector<Frame> &frames)
{
    buffer_.insert(buffer_.end(), data, data + len);

    size_t pos = 0;
    while (true)
    {
        /* 重同步：丢弃帧外的非 SOF 字节，文本控制台的回显也在这里被滤掉 */
        while (pos < buffer_.size() && buffer_[pos] != kFrameSof)
        {
            ++pos;
            ++stats_.dropped_bytes;
        }
        const size_t avail = buffer_.size() - pos;
        if (avail < kFrameHeaderSize)
        {
            break;
        }

        /* 帧头校验：LEN 超限或 CRC8 失败时只丢弃首字节 */
        const uint8_t *p = buffer_.data() + pos;
        const size_t payload_len = static_cast<size_t>(p[1]) | (static_cast<size_t>(p[2]) << 8);
        if (payload_len > kFrameMaxPayload)
        {
            ++stats_.len_errors;
            ++stats_.dropped_bytes;
            ++pos;
            continue;
        }
        if (Crc8(p, kCrcHeaderSpan) != p[4])
        {
            ++stats_.crc8_errors;
            ++stats_.dropped_bytes;
            ++pos;
            continue;
        }

        /* 整帧校验：数据不足时等待下次送入，CRC16 失败同样只丢弃首字节 */
        const size_t total = kFrameOverhead + payload_len;
        if (avail < total)
        {
            break;
        }
        const uint16_t crc = static_cast<uint16_t>(p[total - 2] | (p[total - 1] << 8));
        if (Crc16(p, total - 2) != crc)
        {
            ++stats_.crc16_errors;
            ++stats_.dropped_bytes;
            ++pos;
            continue;
        }

        /* 取出有效帧 */
        Frame frame;
        frame.cmd = static_cast<uint16_t>(p[kCmdOffset] | (p[kCmdOffset + 1] << 8));
        frame.seq = p[3];
        frame.payload.assign(p + kPayloadOffset, p + kPayloadOffset + payload_len);
        frames.push_back(std::move(frame));
        ++stats_.frames_ok;
        pos += total;
    }

    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(pos));
}

void FrameParser::Reset()
{
    buffer_.clear();
}

const ParserStats &FrameParser::Stats() const
{
    return stats_;
}
}  // namespace vision
