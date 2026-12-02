#pragma once

#include <string>

namespace yq_dart_aim {

// 融合工作模式。字符串与 /fusion/status.mode、契约完全一致。
enum class FusionMode {
    kDualFused,
    kSingleTele,
    kSingleWide,
    kCoasting,
    kNoData,
};

const char* fusionModeToString(FusionMode mode);

// 单路输入：fresh 由接收链路给出（回调里置 true），valid 是检测消息自带的
// "选到了目标"。stamp 使用单调时钟秒（接收时刻），仲裁器再用
// detection_timeout_ms 复核一次，避免调用方忘记更新 fresh 时把旧帧当新帧。
struct FusionLaneInput {
    bool valid = false;
    bool fresh = false;
    double stamp = 0.0;
};

struct FusionArbiterConfig {
    int detection_timeout_ms = 300;
    int coast_ms = 500;
    int hysteresis_frames = 3;
    bool mapping_calibrated = false;
};

struct FusionDecision {
    FusionMode mode = FusionMode::kNoData;

    // 本帧应参与 KF 更新的量测。DUAL_FUSED 且映射未标定时只置 use_tele；
    // 长焦失效、宽焦仍在时 use_wide 作为备份（单路宽焦也走这里）。
    bool use_tele = false;
    bool use_wide = false;

    bool hold_last_error = false;  // COASTING：保持上次误差，aim_info=0
    bool send_zero = false;        // NO_DATA：send(0, 0)
    bool changed = false;          // 本帧模式是否完成切换（过了滞回）
    std::string detail;            // 中文仲裁说明，直接进 /fusion/status
};

// 纯 C++ 状态机，不依赖 rclcpp。调用方按固定节奏（融合节点 30Hz）喂入两路最新状态。
class FusionArbiter {
public:
    explicit FusionArbiter(const FusionArbiterConfig& config = {});

    // 参数运行期可改：mapping_calibrated / timeout / coast / hysteresis 下一帧生效。
    void setConfig(const FusionArbiterConfig& config);
    const FusionArbiterConfig& config() const { return config_; }

    // 推进一帧。now_s 必须是单调时钟秒；返回值描述本帧应走的处理分支。
    FusionDecision step(double now_s, const FusionLaneInput& tele, const FusionLaneInput& wide);

    FusionMode mode() const { return mode_; }

    // 清空模式与滞回计数（节点重启/重新标定后可调用）
    void reset();

private:
    bool laneOnline(const FusionLaneInput& lane, double now_s) const;
    FusionMode rawMode(bool tele_online, bool wide_online, double now_s) const;
    std::string buildDetail(const FusionDecision& decision,
                            bool tele_online,
                            bool wide_online,
                            double now_s) const;

    FusionArbiterConfig config_;
    FusionMode mode_ = FusionMode::kNoData;
    FusionMode pending_mode_ = FusionMode::kNoData;
    int pending_count_ = 0;
    bool has_last_valid_ = false;
    double last_valid_s_ = 0.0;
};

}  // namespace yq_dart_aim