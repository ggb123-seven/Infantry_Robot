/*
 * 上位机通信链路设备层实现
 *
 * 收到命令帧后只更新命令快照与统计，命令是否被控制模块采纳由上层决定
 * 超过 HOST_LINK_TIMEOUT_MS 没有有效命令即撤销快照，避免断链后沿用旧命令
 */

/* Includes ----------------------------------------------------------------- */
#include "device/host_link.h"

#include <string.h>

/* Private variables ------------------------------------------------------- */
static FrameProtocol_Parser_t host_link_parser; /* 命令帧解析器 */
static HostLink_Command_t host_link_command;    /* 最近一帧命令快照 */
static HostLink_Stats_t host_link_stats;        /* 链路统计 */
static bool host_link_has_command = false;      /* 当前是否存在在线命令 */
static uint8_t host_link_tx_seq = 0U;           /* 状态帧序号 */

/* Private function --------------------------------------------------------- */
static void HostLink_StoreCommand(const FrameProtocol_Frame_t *frame, uint32_t now_ms);
static void HostLink_ClearCommand(void);

/* Exported functions ------------------------------------------------------- */
/**
 * @brief 初始化链路状态与帧解析器
 *
 * @return 无返回值
 */
void HostLink_Init(void)
{
    FrameProtocol_ParserInit(&host_link_parser);
    memset(&host_link_command, 0, sizeof(host_link_command));
    memset(&host_link_stats, 0, sizeof(host_link_stats));
    host_link_has_command = false;
    host_link_tx_seq = 0U;
}

/**
 * @brief 判断一包数据是否属于二进制帧
 *
 * @param first_byte 数据包首字节
 * @return bool 属于二进制帧返回 true，属于文本命令返回 false
 */
bool HostLink_IsFrameData(uint8_t first_byte)
{
    /* 解析器持有半帧说明上一包数据还没收完，本包必须继续交给帧解析器 */
    if (host_link_parser.length > 0U)
    {
        return true;
    }
    return first_byte == FRAME_PROTOCOL_SOF;
}

/**
 * @brief 向链路喂入一包 USB 数据
 *
 * @param data 数据首地址
 * @param length 数据字节数
 * @param now_ms 收到该包数据的时刻，单位：ms
 * @return uint8_t 本次解析出的有效命令帧数
 */
uint8_t HostLink_Feed(const uint8_t *data, uint16_t length, uint32_t now_ms)
{
    uint8_t command_count = 0U;

    for (uint16_t index = 0U; index < length; index++)
    {
        FrameProtocol_Frame_t frame;
        if (FrameProtocol_Feed(&host_link_parser, data[index], &frame) == 0U)
        {
            continue;
        }

        if (frame.cmd_id == HOST_LINK_CMD_ID_COMMAND)
        {
            HostLink_StoreCommand(&frame, now_ms);
            command_count++;
        }
    }

    host_link_stats.rx_errors = host_link_parser.error_count;
    return command_count;
}

/**
 * @brief 按当前时间刷新在线状态与失联处理
 *
 * @param now_ms 当前系统时间，单位：ms
 * @return 无返回值
 */
void HostLink_Update(uint32_t now_ms)
{
    if (host_link_has_command == false)
    {
        host_link_stats.online = false;
        return;
    }

    /* 时间戳按无符号回绕计算，32 位毫秒计在 49 天后回绕仍然成立 */
    if ((uint32_t)(now_ms - host_link_stats.last_rx_ms) > HOST_LINK_TIMEOUT_MS)
    {
        HostLink_ClearCommand();
        return;
    }

    host_link_stats.online = true;
}

/**
 * @brief 查询是否已有有效命令
 *
 * @return bool 存在有效且在线的命令返回 true
 */
bool HostLink_HasCommand(void)
{
    return host_link_has_command;
}

/**
 * @brief 取最近一帧命令快照
 *
 * @return const HostLink_Command_t * 命令快照地址，无有效命令时为零值
 */
const HostLink_Command_t *HostLink_GetCommand(void)
{
    return &host_link_command;
}

/**
 * @brief 组一帧机器人状态
 *
 * @param out 输出缓冲首地址
 * @param capacity 输出缓冲容量，单位：字节
 * @param now_ms 当前系统时间，单位：ms
 * @param status_bits 状态位，取自 HOST_LINK_STATUS_*
 * @return uint16_t 成功返回整帧字节数，容量不足返回 0
 */
uint16_t HostLink_PackState(uint8_t *out, uint16_t capacity, uint32_t now_ms, uint32_t status_bits)
{
    HostLink_State_t state;
    memset(&state, 0, sizeof(state));

    /* 链路自检字段：时间、状态位与收发统计 */
    state.tick_ms = now_ms;
    state.status_bits = status_bits;
    state.last_rx_seq = host_link_stats.last_rx_seq;
    state.rx_frames = host_link_stats.rx_frames;
    state.rx_errors = host_link_stats.rx_errors;
    state.tx_frames = host_link_stats.tx_frames + 1U;

    const uint16_t frame_len = FrameProtocol_Pack(HOST_LINK_CMD_ID_STATE, (const uint8_t *)&state,
                                                  (uint16_t)sizeof(state), host_link_tx_seq, out, capacity);
    if (frame_len == 0U)
    {
        return 0U;
    }

    host_link_tx_seq++;
    host_link_stats.tx_frames++;
    return frame_len;
}

/**
 * @brief 取链路统计快照
 *
 * @return const HostLink_Stats_t * 统计快照地址
 */
const HostLink_Stats_t *HostLink_GetStats(void)
{
    return &host_link_stats;
}

/* Private function --------------------------------------------------------- */
/**
 * @brief 解析出的命令帧写入快照并刷新统计
 *
 * @param frame 已通过校验的命令帧
 * @param now_ms 收到该帧的时刻，单位：ms
 * @return 无返回值
 */
static void HostLink_StoreCommand(const FrameProtocol_Frame_t *frame, uint32_t now_ms)
{
    /* 长度与命令结构体不一致说明两端协议版本不同，按错误帧丢弃 */
    if (frame->payload_len != (uint16_t)sizeof(HostLink_Command_t))
    {
        host_link_parser.error_count++;
        host_link_stats.rx_errors = host_link_parser.error_count;
        return;
    }

    memcpy(&host_link_command, frame->payload, sizeof(host_link_command));
    host_link_stats.rx_frames++;
    host_link_stats.last_rx_seq = frame->seq;
    host_link_stats.last_rx_ms = now_ms;
    host_link_has_command = true;
}

/**
 * @brief 撤销命令快照，失联后调用
 *
 * @return 无返回值
 */
static void HostLink_ClearCommand(void)
{
    memset(&host_link_command, 0, sizeof(host_link_command));
    host_link_has_command = false;
    host_link_stats.online = false;
}
