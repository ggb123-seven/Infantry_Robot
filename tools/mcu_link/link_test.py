"""上位机链路联调工具

不依赖 ROS2，用 pyserial 直接收发 DJI 风格二进制帧，用于验证固件侧的帧编解码、
状态帧频率与下行命令回执。帧编解码直接复用 ros2_ws 中的 protocol.py，保证两端一致

用法：
    python tools/mcu_link/link_test.py --selftest
    python tools/mcu_link/link_test.py --port COM25 --duration 3
"""

import argparse
import os
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "ros2_ws", "src", "mcu_bridge"))

from mcu_bridge import protocol  # noqa: E402


def selftest():
    """不接硬件，校验打包与解析互为逆运算，并确认坏帧会被丢弃"""
    seq = 7
    frame = protocol.pack_command(seq, vx_mmps=1234, vy_mmps=500, wz_mradps=-250,
                                  yaw_cdeg=4500, pitch_cdeg=-1200, chassis_mode=2, fire_mode=1, flags=1)

    assert frame[0] == protocol.SOF
    assert len(frame) == protocol.HEADER_LEN + protocol.CMD_LEN + protocol.STRUCT_COMMAND.size + protocol.TAIL_LEN

    cmd_id, got_seq, payload, consumed = protocol.parse(frame)
    assert cmd_id == protocol.CMD_ID_COMMAND, "命令号不匹配"
    assert got_seq == seq, "序号不匹配"
    assert consumed == len(frame), "消费长度不匹配"

    command = protocol.unpack_command(payload)
    assert command["vx_mmps"] == 1234
    assert command["wz_mradps"] == -250
    assert command["yaw_cdeg"] == 4500
    assert command["pitch_cdeg"] == -1200
    assert command["chassis_mode"] == 2
    assert command["fire_mode"] == 1
    assert command["flags"] == 1

    # 状态帧的外形与固件 HostLink_State_t 必须一致，载荷 42 字节
    state = protocol.STRUCT_STATE
    assert state.size == 42, "状态帧载荷长度与固件不一致：%d" % state.size
    sample = state.pack(1000, protocol.STATUS_INIT_DONE, 3, 10, 2, 11, 10000, 0, 0, 0, 4000, -500, 1, 2, 3, 4)
    parsed = protocol.unpack_state(sample)
    assert parsed["init_done"] is True
    assert parsed["gimbal_cdeg"] == [4000, -500]
    assert parsed["wheel_rpm"] == [1, 2, 3, 4]

    # 篡改一个字节后必须校验失败，并按一个字节重同步
    broken = bytearray(frame)
    broken[-1] ^= 0xFF
    result = protocol.parse(broken)
    assert result is not None and result[0] is None and result[3] == 1, "坏帧未被丢弃"

    # 前置垃圾数据后应能重新找到帧头
    stream = bytes([0x00, 0x11, 0xA5, 0xFF]) + frame
    consumed_total = 0
    while True:
        result = protocol.parse(stream[consumed_total:])
        if result is None:
            break
        cmd_id, _, _, consumed = result
        consumed_total += consumed
        if cmd_id == protocol.CMD_ID_COMMAND:
            break
    assert cmd_id == protocol.CMD_ID_COMMAND, "重同步失败"

    print("selftest OK：命令帧 %d 字节，状态帧载荷 %d 字节，整帧 %d 字节"
          % (len(frame), state.size, protocol.HEADER_LEN + protocol.CMD_LEN + state.size + protocol.TAIL_LEN))


def run(port, duration_s, command_rate_hz):
    """持续下发命令帧并统计状态帧，返回统计结果"""
    import serial

    link = serial.Serial(port, 115200, timeout=0.01)
    buffer = bytearray()
    state_count = 0
    error_count = 0
    stale_tick_count = 0
    first_tick = None
    last_tick = None
    last_state = None
    seq = 0

    deadline = time.monotonic() + duration_s
    next_send = time.monotonic()

    while time.monotonic() < deadline:
        now = time.monotonic()
        if now >= next_send:
            # 里程计固定在零位，仅用于验证链路，不驱动实车
            buffer_send = protocol.pack_command(seq)
            link.write(buffer_send)
            seq = (seq + 1) & 0xFF
            next_send += 1.0 / command_rate_hz

        chunk = link.read(256)
        if chunk:
            buffer.extend(chunk)

        while True:
            result = protocol.parse(buffer)
            if result is None:
                break
            cmd_id, _got_seq, payload, consumed = result
            del buffer[:consumed]

            if cmd_id is None:
                error_count += 1
                continue
            if cmd_id == protocol.CMD_ID_STATE and len(payload) == protocol.STRUCT_STATE.size:
                state_count += 1
                last_state = protocol.unpack_state(payload)
                if first_tick is None:
                    first_tick = last_state["tick_ms"]
                elif last_tick is not None and last_state["tick_ms"] <= last_tick:
                    stale_tick_count += 1
                last_tick = last_state["tick_ms"]

    link.close()

    elapsed_ms = (last_tick - first_tick) if (first_tick is not None and last_tick is not None) else 0
    rate = (state_count - 1) * 1000.0 / elapsed_ms if elapsed_ms > 0 else 0.0

    print("端口 %s 测试 %.1f 秒" % (port, duration_s))
    print("收到状态帧 %d 帧，解析错误 %d 次，时间戳未前进 %d 次，实测频率 %.1f Hz"
          % (state_count, error_count, stale_tick_count, rate))
    if last_state is None:
        print("没有任何状态帧，检查固件是否已烧录本链路代码")
        return 1

    print("固件 tick %d ms，init_done=%s，host_online=%s，telemetry_stale=%s"
          % (last_state["tick_ms"], last_state["init_done"], last_state["host_online"],
             last_state["telemetry_stale"]))
    print("固件侧计数：rx_frames=%d rx_errors=%d tx_frames=%d last_rx_seq=%d"
          % (last_state["rx_frames"], last_state["rx_errors"], last_state["tx_frames"],
             last_state["last_rx_seq"]))

    if last_state["rx_frames"] == 0:
        print("固件没有收到任何命令帧，检查下行方向")
        return 1
    if error_count > 0:
        print("存在解析错误，检查波特率、帧长与校验实现")
        return 1
    print("链路双向正常")
    return 0


def diag(port, duration_s):
    """诊断状态帧节奏：区分固件实际发送频率与主机侧接收频率，并核对两边时间基准"""
    import serial

    link = serial.Serial(port, 115200, timeout=0.01)
    buffer = bytearray()
    ticks = []
    seqs = []
    tx_counts = []
    wall_start = time.monotonic()
    deadline = wall_start + duration_s

    while time.monotonic() < deadline:
        chunk = link.read(4096)
        if chunk:
            buffer.extend(chunk)

        while True:
            result = protocol.parse(buffer)
            if result is None:
                break
            cmd_id, got_seq, payload, consumed = result
            del buffer[:consumed]
            if cmd_id == protocol.CMD_ID_STATE and len(payload) == protocol.STRUCT_STATE.size:
                state = protocol.unpack_state(payload)
                ticks.append(state["tick_ms"])
                seqs.append(got_seq)
                tx_counts.append(state["tx_frames"])

    wall_ms = (time.monotonic() - wall_start) * 1000.0
    link.close()

    if len(ticks) < 3:
        print("状态帧太少，无法诊断")
        return 1

    tick_span = ticks[-1] - ticks[0]
    seq_steps = [(seqs[index + 1] - seqs[index]) & 0xFF for index in range(len(seqs) - 1)]
    repeat_pairs = sum(1 for index in range(len(ticks) - 1) if ticks[index + 1] == ticks[index])

    print("收到 %d 帧，固件时间戳跨度 %d ms，墙钟耗时 %.0f ms" % (len(ticks), tick_span, wall_ms))
    print("固件时间基准 / 墙钟 = %.3f" % (tick_span / wall_ms if wall_ms else 0.0))
    print("主机侧接收频率 %.1f Hz" % ((len(ticks) - 1) * 1000.0 / tick_span if tick_span else 0.0))
    print("固件自报发送频率 %.1f Hz"
          % ((tx_counts[-1] - tx_counts[0]) * 1000.0 / tick_span if tick_span else 0.0))
    print("时间戳相同的相邻帧 %d 对，序号步进分布 %s" % (repeat_pairs, sorted(set(seq_steps))))
    print("固件侧计数 tx_frames=%d rx_frames=%d" % (state["tx_frames"], state["rx_frames"]))
    return 0


def main():
    parser = argparse.ArgumentParser(description="上位机链路联调工具")
    parser.add_argument("--port", help="串口设备，例如 COM25 或 /dev/ttyACM0")
    parser.add_argument("--duration", type=float, default=3.0, help="测试时长，单位：秒")
    parser.add_argument("--rate", type=float, default=50.0, help="命令帧下发频率，单位：Hz")
    parser.add_argument("--selftest", action="store_true", help="只做本地编解码自检，不打开串口")
    parser.add_argument("--diag", action="store_true", help="诊断状态帧节奏，不发命令帧")
    arguments = parser.parse_args()

    if arguments.selftest:
        selftest()
        return 0

    if not arguments.port:
        parser.error("未指定 --port，且没有选择 --selftest")

    if arguments.diag:
        return diag(arguments.port, arguments.duration)

    return run(arguments.port, arguments.duration, arguments.rate)


if __name__ == "__main__":
    sys.exit(main())
