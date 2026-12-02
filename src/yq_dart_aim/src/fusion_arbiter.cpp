#include "yq_dart_aim/fusion_arbiter.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace yq_dart_aim {

const char* fusionModeToString(FusionMode mode) {
    switch (mode) {
        case FusionMode::kDualFused:
            return "DUAL_FUSED";
        case FusionMode::kSingleTele:
            return "SINGLE_TELE";
        case FusionMode::kSingleWide:
            return "SINGLE_WIDE";
        case FusionMode::kCoasting:
            return "COASTING";
        case FusionMode::kNoData:
        default:
            return "NO_DATA";
    }
}

FusionArbiter::FusionArbiter(const FusionArbiterConfig& config) : config_(config) {}

void FusionArbiter::setConfig(const FusionArbiterConfig& config) {
    // 只覆盖配置；当前模式和滞回计数保持，避免改一个 KF 参数导致模式重新确认。
    config_ = config;
    if (config_.hysteresis_frames < 1) config_.hysteresis_frames = 1;
    if (config_.detection_timeout_ms < 0) config_.detection_timeout_ms = 0;
    if (config_.coast_ms < 0) config_.coast_ms = 0;
}

void FusionArbiter::reset() {
    mode_ = FusionMode::kNoData;
    pending_mode_ = FusionMode::kNoData;
    pending_count_ = 0;
    has_last_valid_ = false;
    last_valid_s_ = 0.0;
}

bool FusionArbiter::laneOnline(const FusionLaneInput& lane, double now_s) const {
    if (!lane.valid || !lane.fresh) return false;

    // stamp=0 视为未提供时间戳，只依赖 fresh（方便调用方做简单测试）；
    // 正常节点传入单调时钟接收时刻，这里会再复核一次超时。
    if (lane.stamp <= 0.0) return true;
    const double age_ms = (now_s - lane.stamp) * 1000.0;
    return age_ms <= static_cast<double>(config_.detection_timeout_ms);
}

FusionMode FusionArbiter::rawMode(bool tele_online, bool wide_online, double now_s) const {
    if (tele_online && wide_online) return FusionMode::kDualFused;
    if (tele_online) return FusionMode::kSingleTele;
    if (wide_online) return FusionMode::kSingleWide;

    if (has_last_valid_ && (now_s - last_valid_s_) * 1000.0 <= static_cast<double>(config_.coast_ms)) {
        return FusionMode::kCoasting;
    }
    return FusionMode::kNoData;
}

FusionDecision FusionArbiter::step(double now_s, const FusionLaneInput& tele,
                                   const FusionLaneInput& wide) {
    const bool tele_online = laneOnline(tele, now_s);
    const bool wide_online = laneOnline(wide, now_s);
    if (tele_online || wide_online) {
        has_last_valid_ = true;
        last_valid_s_ = now_s;
    }

    const FusionMode raw = rawMode(tele_online, wide_online, now_s);

    // ── 滞回：只有连续 hysteresis_frames 帧目标模式一致才真正切换 ──
    FusionDecision decision;
    decision.changed = false;
    const int need = std::max(1, config_.hysteresis_frames);
    if (raw == mode_) {
        pending_mode_ = mode_;
        pending_count_ = 0;
    } else {
        if (raw == pending_mode_) {
            ++pending_count_;
        } else {
            pending_mode_ = raw;
            pending_count_ = 1;
        }
        if (pending_count_ >= need) {
            mode_ = raw;
            pending_mode_ = raw;
            pending_count_ = 0;
            decision.changed = true;
        }
    }

    decision.mode = mode_;

    // ── 量测选择 ──
    // 注意这里用"当前真实在线状态"决定是否喂量测，而不是只看滞回后的 mode，
    // 这样模式标签还在确认中时也不会把已经失效的一路喂进 KF。
    switch (mode_) {
        case FusionMode::kDualFused:
            decision.use_tele = tele_online;
            if (config_.mapping_calibrated) {
                decision.use_wide = wide_online;
            } else {
                // 映射未标定：宽焦坐标不能和长焦直接融合，只在长焦失效时当备份
                decision.use_wide = wide_online && !tele_online;
            }
            break;
        case FusionMode::kSingleTele:
            decision.use_tele = tele_online;
            break;
        case FusionMode::kSingleWide:
            decision.use_wide = wide_online;
            break;
        case FusionMode::kCoasting:
            decision.hold_last_error = true;
            break;
        case FusionMode::kNoData:
            decision.send_zero = true;
            break;
    }

    decision.detail = buildDetail(decision, tele_online, wide_online, now_s);
    return decision;
}

std::string FusionArbiter::buildDetail(const FusionDecision& decision,
                                       bool tele_online,
                                       bool wide_online,
                                       double now_s) const {
    switch (decision.mode) {
        case FusionMode::kDualFused:
            if (config_.mapping_calibrated) {
                return "双路融合（长焦+宽焦）";
            }
            return "双路在线（映射未标定，仅长焦参与融合）";
        case FusionMode::kSingleTele:
            return "仅长焦有效";
        case FusionMode::kSingleWide:
            if (!config_.mapping_calibrated) {
                return "仅宽焦有效（映射未标定，按当前参数映射）";
            }
            return "仅宽焦有效（已映射到长焦帧）";
        case FusionMode::kCoasting: {
            double remaining = 0.0;
            if (has_last_valid_) {
                remaining = static_cast<double>(config_.coast_ms) - (now_s - last_valid_s_) * 1000.0;
            }
            remaining = std::max(0.0, remaining);
            char buf[96];
            snprintf(buf, sizeof(buf), "双路失效，滑行保持 %.0fms（aim_info=0）", remaining);
            return std::string(buf);
        }
        case FusionMode::kNoData:
        default:
            if (!tele_online && !wide_online) {
                return "双路失效超时，下发 0";
            }
            return "等待有效检测";
    }
}

}  // namespace yq_dart_aim