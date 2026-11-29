"""上位机与下位机之间的二进制帧编解码

帧格式与 DJI 裁判系统串口协议一致，字节序统一小端

    偏移  长度  字段
    0     1     SOF，固定 0xA5
    1     2     载荷长度，只表示载荷字节数
    3     1     序号，发送方每帧递增
    4     1     帧头 CRC8，覆盖前 4 字节
    5     2     命令号
    7     N     载荷
    7+N   2     整帧 CRC16

校验参数：CRC8 多项式 0x31、初值 0xFF；CRC16 多项式 0x1021 反射、初值 0xFFFF
下位机对应实现为 User/component/crc8.c、crc16.c 与 frame_protocol.c，两端必须同步修改
"""

import struct

SOF = 0xA5
HEADER_LEN = 5
CMD_LEN = 2
TAIL_LEN = 2
MAX_PAYLOAD = 48

CMD_ID_COMMAND = 0x7F01  # 上位机下发控制命令，私有区间
CMD_ID_STATE = 0x7F02    # 下位机上报机器人状态，私有区间

STATUS_INIT_DONE = 1 << 0
STATUS_HOST_ONLINE = 1 << 1
STATUS_TELEMETRY_STALE = 1 << 2

# 命令帧载荷，14 字节，五个 int16 定点量加四个状态字节
STRUCT_COMMAND = struct.Struct("<hhhhhBBBB")

# 状态帧载荷，42 字节，与 User/device/host_link.h 的 HostLink_State_t 逐字段对应
STRUCT_STATE = struct.Struct("<IIHIII4h2h4h")


def crc8(data, crc=0xFF):
    """计算 CRC-8，多项式 0x31，初值 0xFF"""
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x31) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def crc16(data, crc=0xFFFF):
    """计算 CRC-16/MCRF4XX，反射多项式 0x8408，初值 0xFFFF"""
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0x8408
            else:
                crc >>= 1
    return crc & 0xFFFF


def pack(cmd_id, payload, seq):
    """打包一帧，返回完整字节串"""
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("载荷长度 %d 超过上限 %d" % (len(payload), MAX_PAYLOAD))

    header = struct.pack("<BHB", SOF, len(payload), seq & 0xFF)
    header += bytes([crc8(header)])
    frame = header + struct.pack("<H", cmd_id) + payload
    return frame + struct.pack("<H", crc16(frame))


def parse(buffer):
    """从字节流中切出一帧

    返回 (cmd_id, seq, payload, consumed)，数据不足返回 None；校验失败时 consumed
    为 1，调用方应丢弃一个字节后重新扫描，与下位机解析器的重同步策略一致
    """
    if len(buffer) < HEADER_LEN:
        return None

    if buffer[0] != SOF:
        return (None, None, None, 1)

    payload_len = buffer[1] | (buffer[2] << 8)
    if payload_len > MAX_PAYLOAD:
        return (None, None, None, 1)

    total = HEADER_LEN + CMD_LEN + payload_len + TAIL_LEN
    if len(buffer) < total:
        return None

    if crc8(buffer[:4]) != buffer[4]:
        return (None, None, None, 1)

    if crc16(buffer[: total - TAIL_LEN]) != struct.unpack("<H", buffer[total - TAIL_LEN:total])[0]:
        return (None, None, None, 1)

    cmd_id = struct.unpack("<H", buffer[5:7])[0]
    seq = buffer[3]
    return (cmd_id, seq, bytes(buffer[7: 7 + payload_len]), total)


def pack_command(seq, vx_mmps=0, vy_mmps=0, wz_mradps=0, yaw_cdeg=0, pitch_cdeg=0,
                 chassis_mode=0, fire_mode=0, flags=0):
    """打包控制命令帧，线速度单位 mm/s、角速度单位 mrad/s、角度单位 0.01 deg"""
    payload = STRUCT_COMMAND.pack(int(vx_mmps), int(vy_mmps), int(wz_mradps), int(yaw_cdeg),
                                  int(pitch_cdeg), int(chassis_mode), int(fire_mode), int(flags), 0)
    return pack(CMD_ID_COMMAND, payload, seq)


def unpack_command(payload):
    """解出命令帧字段，键名与下位机结构体一致"""
    values = STRUCT_COMMAND.unpack(payload)
    return {
        "vx_mmps": values[0],
        "vy_mmps": values[1],
        "wz_mradps": values[2],
        "yaw_cdeg": values[3],
        "pitch_cdeg": values[4],
        "chassis_mode": values[5],
        "fire_mode": values[6],
        "flags": values[7],
    }


def unpack_state(payload):
    """解出状态帧字段，四元数按 10000 缩放、角度单位 0.01 deg、轮速单位 rpm"""
    values = STRUCT_STATE.unpack(payload)
    return {
        "tick_ms": values[0],
        "status_bits": values[1],
        "last_rx_seq": values[2],
        "rx_frames": values[3],
        "rx_errors": values[4],
        "tx_frames": values[5],
        "quat": [value / 10000.0 for value in values[6:10]],
        "gimbal_cdeg": list(values[10:12]),
        "wheel_rpm": list(values[12:16]),
        "init_done": bool(values[1] & STATUS_INIT_DONE),
        "host_online": bool(values[1] & STATUS_HOST_ONLINE),
        "telemetry_stale": bool(values[1] & STATUS_TELEMETRY_STALE),
    }
