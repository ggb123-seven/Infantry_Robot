/*
 * 协议层单元测试：CRC、帧编解码、解析器重同步、状态解包
 * 标准值由独立的 Python 实现按固件文档参数算出，不是用被测代码自己生成的
 * 不依赖串口和下位机，可在任意机器上运行
 */

/* Includes ---------------------------------------------------------------------- */
#include <cstdio>
#include <cstring>
#include <vector>

#include "protocol/crc.hpp"
#include "protocol/frame.hpp"
#include "protocol/messages.hpp"

#define CHECK(cond)                                                        \
    do                                                                     \
    {                                                                      \
        if (!(cond))                                                       \
        {                                                                  \
            std::fprintf(stderr, "失败 %s:%d  %s\n", __FILE__, __LINE__, #cond); \
            ++g_failures;                                                  \
        }                                                                  \
    } while (0)

/* Private define ---------------------------------------------------------------- */
namespace
{
int g_failures = 0;  /* 失败断言计数 */

/* 下发命令标准帧：seq=7，vx=100 vy=-200 wz=300 yaw=-50 pitch=1234 chassis_mode=1 fire_mode=2 flags=1 */
const uint8_t kGoldenCommandFrame[] = {
    0xA5, 0x0E, 0x00, 0x07, 0xA3, 0x01, 0x7F, 0x64, 0x00, 0x38, 0xFF, 0x2C,
    0x01, 0xCE, 0xFF, 0xD2, 0x04, 0x01, 0x02, 0x01, 0x00, 0x73, 0x14,
};

/* 上报状态标准帧：seq=9，tick=123456 status=3 last_seq=77 rx=1000 rx_err=2 tx=999 */
/* quat={10000,-5,300,-20} gimbal={1234,-4321} wheel={100,-100,200,-200} */
const uint8_t kGoldenStateFrame[] = {
    0xA5, 0x2A, 0x00, 0x09, 0xEC, 0x02, 0x7F, 0x40, 0xE2, 0x01, 0x00, 0x03, 0x00, 0x00, 0x00, 0x4D, 0x00, 0xE8,
    0x03, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0xE7, 0x03, 0x00, 0x00, 0x10, 0x27, 0xFB, 0xFF, 0x2C, 0x01, 0xEC,
    0xFF, 0xD2, 0x04, 0x1F, 0xEF, 0x64, 0x00, 0x9C, 0xFF, 0xC8, 0x00, 0x38, 0xFF, 0xD4, 0xD4,
};

/* 伪帧头：SOF、LEN=10、SEQ=0 加正确的 CRC8，用来验证 CRC16 失败后能重新同步到后面的真帧 */
const uint8_t kFakeHeader[] = {0xA5, 0x0A, 0x00, 0x00, 0x1D};

void TestCrcVectors()
{
    /* CRC16 的 0x6F91 是 CRC-16/MCRF4XX 公认的校验值，CRC8 的 0xF7 来自独立 Python 实现 */
    const uint8_t text[] = {0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39};
    CHECK(vision::Crc8(text, sizeof(text)) == 0xF7);
    CHECK(vision::Crc16(text, sizeof(text)) == 0x6F91);
}

void TestEncodeGolden()
{
    vision::HostCommand command{};
    command.vx_mmps = 100;
    command.vy_mmps = -200;
    command.wz_mradps = 300;
    command.yaw_cdeg = -50;
    command.pitch_cdeg = 1234;
    command.chassis_mode = 1;
    command.fire_mode = 2;
    command.flags = 1;

    uint8_t payload[vision::kHostCommandSize];
    vision::PackHostCommand(command, payload);
    uint8_t frame[vision::kFrameMaxSize];
    const size_t size = vision::EncodeFrame(vision::kCmdHostCommand, 7, payload, sizeof(payload), frame);
    CHECK(size == sizeof(kGoldenCommandFrame));
    CHECK(std::memcmp(frame, kGoldenCommandFrame, sizeof(kGoldenCommandFrame)) == 0);
}

void TestParseGoldenState()
{
    vision::FrameParser parser;
    std::vector<vision::Frame> frames;
    parser.Feed(kGoldenStateFrame, sizeof(kGoldenStateFrame), frames);
    CHECK(frames.size() == 1);
    if (frames.size() != 1)
    {
        return;
    }
    CHECK(frames[0].cmd == vision::kCmdMcuState);
    CHECK(frames[0].seq == 9);

    vision::McuState state{};
    CHECK(vision::UnpackMcuState(frames[0].payload.data(), frames[0].payload.size(), state));
    CHECK(state.tick_ms == 123456u);
    CHECK(state.status_bits == 3u);
    CHECK(state.last_rx_seq == 77);
    CHECK(state.rx_frames == 1000u);
    CHECK(state.rx_errors == 2u);
    CHECK(state.tx_frames == 999u);
    CHECK(state.quat[0] == 10000 && state.quat[1] == -5 && state.quat[2] == 300 && state.quat[3] == -20);
    CHECK(state.gimbal_cdeg[0] == 1234 && state.gimbal_cdeg[1] == -4321);
    CHECK(state.wheel_rpm[0] == 100 && state.wheel_rpm[1] == -100);
    CHECK(state.wheel_rpm[2] == 200 && state.wheel_rpm[3] == -200);
}

void TestByteByByte()
{
    /* 串口一次可能只读到 1 字节，半帧必须能续上 */
    vision::FrameParser parser;
    std::vector<vision::Frame> frames;
    for (size_t i = 0; i < sizeof(kGoldenCommandFrame); ++i)
    {
        parser.Feed(&kGoldenCommandFrame[i], 1, frames);
    }
    CHECK(frames.size() == 1);
    CHECK(parser.Stats().frames_ok == 1);
}

void TestResync()
{
    /* 前缀垃圾加文本控制台回显，再接一个伪帧头，最后是真帧和尾部垃圾 */
    std::vector<uint8_t> stream = {0x6F, 0x6B, 0x0D, 0x0A};
    stream.insert(stream.end(), kFakeHeader, kFakeHeader + sizeof(kFakeHeader));
    stream.insert(stream.end(), kGoldenCommandFrame, kGoldenCommandFrame + sizeof(kGoldenCommandFrame));
    stream.push_back(0x00);
    stream.push_back(0x01);

    vision::FrameParser parser;
    std::vector<vision::Frame> frames;
    parser.Feed(stream.data(), stream.size(), frames);
    CHECK(frames.size() == 1);
    if (frames.size() == 1)
    {
        CHECK(frames[0].cmd == vision::kCmdHostCommand);
        CHECK(frames[0].seq == 7);
        CHECK(frames[0].payload.size() == vision::kHostCommandSize);
    }
    CHECK(parser.Stats().crc16_errors == 1);
}

void TestBadCrc16()
{
    std::vector<uint8_t> bad(kGoldenCommandFrame, kGoldenCommandFrame + sizeof(kGoldenCommandFrame));
    bad[8] ^= 0x01;

    vision::FrameParser parser;
    std::vector<vision::Frame> frames;
    parser.Feed(bad.data(), bad.size(), frames);
    CHECK(frames.empty());
    CHECK(parser.Stats().crc16_errors == 1);

    /* 坏帧之后紧跟的好帧必须能被正常解出 */
    parser.Feed(kGoldenCommandFrame, sizeof(kGoldenCommandFrame), frames);
    CHECK(frames.size() == 1);
}

void TestLenTooLong()
{
    const uint8_t bytes[] = {0xA5, 0x31, 0x00, 0x00, 0x00};
    vision::FrameParser parser;
    std::vector<vision::Frame> frames;
    parser.Feed(bytes, sizeof(bytes), frames);
    CHECK(frames.empty());
    CHECK(parser.Stats().len_errors == 1);
}

void TestUnpackWrongLength()
{
    const uint8_t payload[vision::kMcuStateSize + 1] = {};
    vision::McuState state{};
    CHECK(!vision::UnpackMcuState(payload, vision::kMcuStateSize - 1, state));
    CHECK(!vision::UnpackMcuState(payload, vision::kMcuStateSize + 1, state));
    CHECK(vision::UnpackMcuState(payload, vision::kMcuStateSize, state));
}
}  // namespace

/* Exported functions ------------------------------------------------------------ */
int main()
{
    TestCrcVectors();
    TestEncodeGolden();
    TestParseGoldenState();
    TestByteByByte();
    TestResync();
    TestBadCrc16();
    TestLenTooLong();
    TestUnpackWrongLength();

    if (g_failures == 0)
    {
        std::printf("协议测试全部通过\n");
        return 0;
    }
    std::fprintf(stderr, "协议测试失败 %d 项\n", g_failures);
    return 1;
}
