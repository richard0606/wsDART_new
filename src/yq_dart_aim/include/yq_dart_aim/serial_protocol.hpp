#pragma once

// 下位机串口协议的纯函数实现（无 I/O、无日志、无锁），方便离线单测。
//
// 下行（下位机 -> 本机）：0xAA + VisionSendPacket(12B) + checksum(1B) + 0x55，共 15 字节
//   checksum = 前 12 字节按 uint8 累加和
// 上行（本机 -> 下位机）：0xAA + DartAimPacket(16B) + checksum(1B) + 0x55，共 19 字节
//   checksum 同上

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

#include "common/types.hpp"
#include "common/constants.hpp"

namespace yq_dart_aim {
namespace serial_protocol {

constexpr size_t kRxPacketLen = 1 + sizeof(VisionSendPacket) + 1 + 1;  // 15
constexpr size_t kTxFrameLen = 1 + sizeof(DartAimPacket) + 1 + 1;      // 19

// 组一帧上行数据（一次 write 写完整帧，保证包不被拆开）
inline std::array<uint8_t, kTxFrameLen> encodeAimFrame(float err_pix, float aim_information) {
    DartAimPacket pkt{};
    pkt.err_of_pix = err_pix;
    pkt.keep_1 = 0.0f;
    pkt.aim_information = aim_information;
    pkt.keep_3 = 0.0f;

    std::array<uint8_t, kTxFrameLen> frame{};
    frame[0] = SERIAL_HEADER;
    const auto* payload = reinterpret_cast<const uint8_t*>(&pkt);
    uint8_t sum = 0;
    for (size_t i = 0; i < sizeof(pkt); ++i) {
        frame[1 + i] = payload[i];
        sum = static_cast<uint8_t>(sum + payload[i]);
    }
    frame[1 + sizeof(pkt)] = sum;
    frame[kTxFrameLen - 1] = SERIAL_TAIL;
    return frame;
}

// 一次 parseVisionStream 的统计（给上层打日志用）
struct ParseStats {
    int packets = 0;          // 解出的合法包数
    int bad_checksum = 0;     // 校验和错误（重同步）
    int bad_tail = 0;         // 尾字节错误（重同步）
    int out_of_range = 0;     // 字段越界（整包丢弃）
    int garbage_bytes = 0;    // 包头前的垃圾字节数
};

// 从 buffer 里解析出所有完整包。已消费的字节从 buffer 头部移除，
// 不足一包的尾巴保留给下一次 read 拼接。
// 每解出一个合法包就覆盖 enemy/cur/encoder_angle（后包覆盖前包，与实时控制语义一致）。
inline ParseStats parseVisionStream(std::vector<uint8_t>& buffer, int& enemy, int& cur,
                                    float& encoder_angle) {
    ParseStats st;
    size_t ri = 0;
    while (true) {
        if (buffer.size() - ri < kRxPacketLen) break;  // 攒不够一整包，等下次

        // 要搜整个剩余缓冲区：垃圾数据可能很长，只看首个窗口会漏掉窗口之后的包头
        const auto begin = buffer.begin() + static_cast<ptrdiff_t>(ri);
        const auto header = std::find(begin, buffer.end(), SERIAL_HEADER);
        if (header == buffer.end()) {
            // 整个缓冲区都没有包头：全部是垃圾。必须丢弃，否则对端不按协议发数据时
            // rx_buffer 会无限增长（内存泄漏）。
            st.garbage_bytes += static_cast<int>(buffer.size() - ri);
            ri = buffer.size();
            break;
        }
        const size_t header_idx = static_cast<size_t>(header - buffer.begin());
        st.garbage_bytes += static_cast<int>(header_idx - ri);
        ri = header_idx;

        if (buffer.size() - ri < kRxPacketLen) break;  // 包被切断，等下次

        uint8_t checksum = 0;
        for (size_t i = 1; i < 1 + sizeof(VisionSendPacket); ++i) {
            checksum = static_cast<uint8_t>(checksum + buffer[ri + i]);
        }
        const size_t checksum_idx = ri + 1 + sizeof(VisionSendPacket);
        if (buffer[checksum_idx] != checksum) {
            ++st.bad_checksum;
            ++ri;  // 从下一个字节重新找包头
            continue;
        }
        if (buffer[checksum_idx + 1] != SERIAL_TAIL) {
            ++st.bad_tail;
            ++ri;
            continue;
        }

        VisionSendPacket data;
        std::memcpy(&data, &buffer[ri + 1], sizeof(data));

        // 合法性校验：enemy 只能是 0=无目标 / 1=前哨站 / 2=基地，cur 只能是 0~3
        // 越界按脏包丢弃（保留上一次的有效值）
        if (data.enemy < 0 || data.enemy > MAX_TARGET_ID ||
            data.cur < 0 || data.cur > MAX_DART_ID) {
            ++st.out_of_range;
            ri += kRxPacketLen;
            continue;
        }

        enemy = data.enemy;
        cur = data.cur;
        encoder_angle = data.encoder_angle;
        ++st.packets;
        ri += kRxPacketLen;
    }
    buffer.erase(buffer.begin(), buffer.begin() + static_cast<ptrdiff_t>(ri));
    return st;
}

}  // namespace serial_protocol
}  // namespace yq_dart_aim
