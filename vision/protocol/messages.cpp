/*
 * 应用层消息的字节打包与解包
 * 偏移依据 docs/analysis/host_link_protocol_v1.md 第 5 节，全部为小端
 */

/* Includes ---------------------------------------------------------------------- */
#include "protocol/messages.hpp"

namespace vision
{
/* Private function -------------------------------------------------------------- */
namespace
{
void PutI16(uint8_t *p, int16_t value)
{
    const uint16_t u = static_cast<uint16_t>(value);
    p[0] = static_cast<uint8_t>(u & 0xFF);
    p[1] = static_cast<uint8_t>(u >> 8);
}

uint16_t GetU16(const uint8_t *p)
{
    return static_cast<uint16_t>(p[0] | (p[1] << 8));
}

int16_t GetI16(const uint8_t *p)
{
    return static_cast<int16_t>(GetU16(p));
}

uint32_t GetU32(const uint8_t *p)
{
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}
}  // namespace

/* Exported functions ------------------------------------------------------------ */
void PackHostCommand(const HostCommand &command, uint8_t *out)
{
    PutI16(out + 0, command.vx_mmps);
    PutI16(out + 2, command.vy_mmps);
    PutI16(out + 4, command.wz_mradps);
    PutI16(out + 6, command.yaw_cdeg);
    PutI16(out + 8, command.pitch_cdeg);
    out[10] = command.chassis_mode;
    out[11] = command.fire_mode;
    out[12] = command.flags;
    out[13] = 0;
}

bool UnpackMcuState(const uint8_t *payload, size_t len, McuState &state)
{
    if (len != kMcuStateSize)
    {
        return false;
    }

    state.tick_ms = GetU32(payload + 0);
    state.status_bits = GetU32(payload + 4);
    state.last_rx_seq = GetU16(payload + 8);
    state.rx_frames = GetU32(payload + 10);
    state.rx_errors = GetU32(payload + 14);
    state.tx_frames = GetU32(payload + 18);
    for (int i = 0; i < 4; ++i)
    {
        state.quat[i] = GetI16(payload + 22 + 2 * i);
    }
    for (int i = 0; i < 2; ++i)
    {
        state.gimbal_cdeg[i] = GetI16(payload + 30 + 2 * i);
    }
    for (int i = 0; i < 4; ++i)
    {
        state.wheel_rpm[i] = GetI16(payload + 34 + 2 * i);
    }
    return true;
}
}  // namespace vision
