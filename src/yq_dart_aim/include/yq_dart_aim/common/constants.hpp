#pragma once

#include <cstdint>

namespace yq_dart_aim {

// 串口协议常量
constexpr uint8_t SERIAL_HEADER = 0xAA;
constexpr uint8_t SERIAL_TAIL = 0x55;

// 目标/飞镖 ID 范围
constexpr int MAX_TARGET_ID = 2;
constexpr int MAX_DART_ID = 3;

// ── 瞄准判定（像素 / 毫秒）──
// 连续多少毫秒 |err_x| < AIM_THRESHOLD 才算"已瞄准"。按时间而不是按帧数：
// 帧率从 30fps 换到 100fps 时判定窗口不变。
constexpr float AIM_THRESHOLD = 1.5f;    // 进入瞄准状态的误差阈值（像素）
constexpr float AIM_DEAD_ZONE = 0.5f;    // 已瞄准后误差小于此值时下发 0（像素）
constexpr int AIM_STEADY_MS = 150;        // 稳定在该阈值内多久算瞄准

// ── 模型推理健康 ──
// 连续失败 >= MODEL_FAIL_MIN_STREAK 次且距上次成功结果超过 MODEL_FAIL_CLEAR_MS，
// 就把旧结果清掉，让主循环走"无目标"分支，避免一直对着过期坐标发 aim=1。
constexpr int MODEL_FAIL_MIN_STREAK = 3;
constexpr int MODEL_FAIL_CLEAR_MS = 1000;
// infer_backend=BPU 且 model_result_max_age_ms=0 时的自动有效期（ORT 单帧 ~500ms，保持不限）
constexpr int MODEL_AUTO_MAX_AGE_BPU_MS = 250;

// ── 串口 ──
// 距最近一包合法数据超过此时长，hasValidData() 变 false：下位机断开后不再沿用旧的目标提示
constexpr int SERIAL_STALE_MS = 500;
constexpr int SERIAL_RX_TIMEOUT_DEFAULT_MS = 3000;

// ── 心跳 ──
// /dart_aim/heartbeat 的发布周期，看门狗用它判断"进程活着但执行器卡死"
constexpr int HEARTBEAT_MS = 200;

// 参数默认值一律在 param_registry.hpp（唯一数据源）与 config/params.yaml，这里不再抄一份。

}  // namespace yq_dart_aim
