// serial_protocol 纯函数的离线单测：组帧、正常包、半包/粘包、校验错、尾错、越界、垃圾、载荷含 0xAA
#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <vector>

#include "yq_dart_aim/serial_protocol.hpp"

using namespace yq_dart_aim;
using serial_protocol::kRxPacketLen;
using serial_protocol::kTxFrameLen;

namespace {

// 按协议组一个下行包：0xAA + payload + checksum + 0x55
std::vector<uint8_t> makeRxPacket(int enemy, int cur, float angle) {
  VisionSendPacket p{};
  p.enemy = enemy;
  p.cur = cur;
  p.encoder_angle = angle;
  std::vector<uint8_t> out;
  out.push_back(SERIAL_HEADER);
  const auto* raw = reinterpret_cast<const uint8_t*>(&p);
  uint8_t sum = 0;
  for (size_t i = 0; i < sizeof(p); ++i) {
    out.push_back(raw[i]);
    sum = static_cast<uint8_t>(sum + raw[i]);
  }
  out.push_back(sum);
  out.push_back(SERIAL_TAIL);
  return out;
}

}  // namespace

static_assert(sizeof(VisionSendPacket) == 12, "VisionSendPacket 必须是 12 字节（与 STM32 对齐）");
static_assert(sizeof(DartAimPacket) == 16, "DartAimPacket 必须是 16 字节（与 STM32 对齐）");
static_assert(kRxPacketLen == 15, "下行整帧 15 字节");
static_assert(kTxFrameLen == 19, "上行整帧 19 字节");

TEST(SerialProtocol, EncodeAimFrameLayout) {
  const auto f = serial_protocol::encodeAimFrame(1.5f, 1.0f);
  EXPECT_EQ(f.size(), kTxFrameLen);
  EXPECT_EQ(f[0], 0xAA);
  EXPECT_EQ(f.back(), 0x55);
  DartAimPacket pkt{};
  std::memcpy(&pkt, f.data() + 1, sizeof(pkt));
  EXPECT_FLOAT_EQ(pkt.err_of_pix, 1.5f);
  EXPECT_FLOAT_EQ(pkt.aim_information, 1.0f);
  EXPECT_FLOAT_EQ(pkt.keep_1, 0.0f);
  uint8_t sum = 0;
  for (size_t i = 1; i < 1 + sizeof(pkt); ++i) sum = static_cast<uint8_t>(sum + f[i]);
  EXPECT_EQ(f[1 + sizeof(pkt)], sum);
}

TEST(SerialProtocol, ParseSinglePacket) {
  std::vector<uint8_t> buf = makeRxPacket(2, 3, 0.5f);
  int enemy = -1, cur = -1;
  float ang = 0.f;
  const auto st = serial_protocol::parseVisionStream(buf, enemy, cur, ang);
  EXPECT_EQ(st.packets, 1);
  EXPECT_EQ(enemy, 2);
  EXPECT_EQ(cur, 3);
  EXPECT_FLOAT_EQ(ang, 0.5f);
  EXPECT_TRUE(buf.empty());
}

TEST(SerialProtocol, ParseTwoPacketsLastWins) {
  std::vector<uint8_t> buf = makeRxPacket(1, 0, 0.1f);
  const auto second = makeRxPacket(2, 2, 0.2f);
  buf.insert(buf.end(), second.begin(), second.end());
  int enemy = 0, cur = 0;
  float ang = 0.f;
  const auto st = serial_protocol::parseVisionStream(buf, enemy, cur, ang);
  EXPECT_EQ(st.packets, 2);
  EXPECT_EQ(enemy, 2);
  EXPECT_EQ(cur, 2);
  EXPECT_FLOAT_EQ(ang, 0.2f);
}

TEST(SerialProtocol, SplitPacketWaitsForMoreBytes) {
  const auto full = makeRxPacket(1, 1, 0.f);
  std::vector<uint8_t> buf(full.begin(), full.begin() + 9);  // 只有前 9 字节
  int enemy = 0, cur = 0;
  float ang = 0.f;
  auto st = serial_protocol::parseVisionStream(buf, enemy, cur, ang);
  EXPECT_EQ(st.packets, 0);
  EXPECT_EQ(buf.size(), 9u);  // 保留给下一次拼接

  buf.insert(buf.end(), full.begin() + 9, full.end());
  st = serial_protocol::parseVisionStream(buf, enemy, cur, ang);
  EXPECT_EQ(st.packets, 1);
  EXPECT_EQ(enemy, 1);
  EXPECT_TRUE(buf.empty());
}

TEST(SerialProtocol, GarbageBeforeHeaderIsCounted) {
  std::vector<uint8_t> buf = {0x00, 0x13, 0x37, 0x7F};
  const auto pkt = makeRxPacket(1, 0, 0.f);
  buf.insert(buf.end(), pkt.begin(), pkt.end());
  int enemy = 0, cur = 0;
  float ang = 0.f;
  const auto st = serial_protocol::parseVisionStream(buf, enemy, cur, ang);
  EXPECT_EQ(st.garbage_bytes, 4);
  EXPECT_EQ(st.packets, 1);
}

TEST(SerialProtocol, GarbageOnlyBufferIsDroppedNotGrown) {
  // 对端不按协议发数据：以前 rx_buffer 会无限增长（内存泄漏），现在必须被丢弃
  std::vector<uint8_t> buf(4096, 0x01);
  int enemy = 0, cur = 0;
  float ang = 0.f;
  const auto st = serial_protocol::parseVisionStream(buf, enemy, cur, ang);
  EXPECT_EQ(st.garbage_bytes, 4096);
  EXPECT_TRUE(buf.empty());
}

TEST(SerialProtocol, BadChecksumResyncs) {
  auto pkt = makeRxPacket(1, 0, 0.f);
  pkt[5] ^= 0xFF;  // 破坏载荷 -> 校验和不匹配
  std::vector<uint8_t> buf = pkt;
  const auto good = makeRxPacket(2, 1, 0.f);
  buf.insert(buf.end(), good.begin(), good.end());
  int enemy = 0, cur = 0;
  float ang = 0.f;
  const auto st = serial_protocol::parseVisionStream(buf, enemy, cur, ang);
  EXPECT_EQ(st.bad_checksum, 1);
  EXPECT_EQ(st.packets, 1);
  EXPECT_EQ(enemy, 2);
}

TEST(SerialProtocol, BadTailResyncs) {
  auto pkt = makeRxPacket(1, 0, 0.f);
  pkt.back() = 0x00;  // 尾字节错
  std::vector<uint8_t> buf = pkt;
  int enemy = -1, cur = -1;
  float ang = 0.f;
  const auto st = serial_protocol::parseVisionStream(buf, enemy, cur, ang);
  EXPECT_EQ(st.bad_tail, 1);
  EXPECT_EQ(st.packets, 0);
  EXPECT_EQ(enemy, -1);  // 保留调用方原值（整包丢弃）
}

TEST(SerialProtocol, OutOfRangeFieldsAreDropped) {
  std::vector<uint8_t> buf = makeRxPacket(7, 0, 0.f);  // enemy 只能 0~2
  int enemy = 1, cur = 1;
  float ang = 0.f;
  auto st = serial_protocol::parseVisionStream(buf, enemy, cur, ang);
  EXPECT_EQ(st.out_of_range, 1);
  EXPECT_EQ(st.packets, 0);
  EXPECT_EQ(enemy, 1);

  buf = makeRxPacket(1, 9, 0.f);  // cur 只能 0~3
  st = serial_protocol::parseVisionStream(buf, enemy, cur, ang);
  EXPECT_EQ(st.out_of_range, 1);
  EXPECT_EQ(cur, 1);
}

TEST(SerialProtocol, HeaderByteInsidePayloadDoesNotConfuse) {
  // angle 的 IEEE754 表示里含 0xAA：0x42AA0000 ≈ 85.0
  const float angle = 85.0f;  // 0x42AA0000 小端: 00 00 AA 42
  const auto pkt = makeRxPacket(1, 2, angle);
  ASSERT_EQ(pkt[1 + 8 + 2], 0xAA);  // 确认载荷里确实有包头字节
  std::vector<uint8_t> buf = pkt;
  int enemy = 0, cur = 0;
  float ang = 0.f;
  const auto st = serial_protocol::parseVisionStream(buf, enemy, cur, ang);
  EXPECT_EQ(st.packets, 1);
  EXPECT_EQ(enemy, 1);
  EXPECT_EQ(cur, 2);
  EXPECT_FLOAT_EQ(ang, 85.0f);
}
