#include <gtest/gtest.h>

#include "yq_dart_aim/fusion_arbiter.hpp"

namespace {

using yq_dart_aim::FusionArbiter;
using yq_dart_aim::FusionArbiterConfig;
using yq_dart_aim::FusionLaneInput;
using yq_dart_aim::FusionMode;

FusionLaneInput lane(bool valid, double stamp) {
    return FusionLaneInput{valid, valid, stamp};
}

FusionArbiterConfig quickConfig(bool calibrated = false) {
    FusionArbiterConfig cfg;
    cfg.detection_timeout_ms = 300;
    cfg.coast_ms = 500;
    cfg.hysteresis_frames = 1;
    cfg.mapping_calibrated = calibrated;
    return cfg;
}

TEST(FusionArbiterTest, DualAndSingleLaneTransitions) {
    FusionArbiter arb(quickConfig(false));

    auto d = arb.step(1.0, lane(true, 1.0), lane(true, 1.0));
    EXPECT_EQ(d.mode, FusionMode::kDualFused);
    EXPECT_TRUE(d.use_tele);
    // 映射未标定：双路在线也只用长焦
    EXPECT_FALSE(d.use_wide);
    EXPECT_NE(d.detail.find("未标定"), std::string::npos);

    d = arb.step(1.1, lane(true, 1.1), lane(false, 1.0));
    EXPECT_EQ(d.mode, FusionMode::kSingleTele);
    EXPECT_TRUE(d.use_tele);
    EXPECT_FALSE(d.use_wide);

    d = arb.step(1.2, lane(false, 1.1), lane(true, 1.2));
    EXPECT_EQ(d.mode, FusionMode::kSingleWide);
    EXPECT_FALSE(d.use_tele);
    EXPECT_TRUE(d.use_wide);
}

TEST(FusionArbiterTest, CalibratedDualUsesBothLanes) {
    FusionArbiter arb(quickConfig(true));
    const auto d = arb.step(1.0, lane(true, 1.0), lane(true, 1.0));
    EXPECT_EQ(d.mode, FusionMode::kDualFused);
    EXPECT_TRUE(d.use_tele);
    EXPECT_TRUE(d.use_wide);
    EXPECT_EQ(d.detail.find("未标定"), std::string::npos);
}

TEST(FusionArbiterTest, CoastThenNoDataAfterTimeout) {
    FusionArbiter arb(quickConfig(false));

    ASSERT_EQ(arb.step(1.0, lane(true, 1.0), lane(true, 1.0)).mode,
              FusionMode::kDualFused);

    // 双路失效 500ms 内：COASTING 保持上次误差，aim_info 由节点置 0
    auto d = arb.step(1.3, lane(false, 1.0), lane(false, 1.0));
    EXPECT_EQ(d.mode, FusionMode::kCoasting);
    EXPECT_TRUE(d.hold_last_error);
    EXPECT_FALSE(d.send_zero);

    // 超过 coast_ms：NO_DATA，节点下发 (0, 0)
    d = arb.step(1.55, lane(false, 1.0), lane(false, 1.0));
    EXPECT_EQ(d.mode, FusionMode::kNoData);
    EXPECT_TRUE(d.send_zero);
}

TEST(FusionArbiterTest, ValidButStaleLaneIsNotFresh) {
    FusionArbiter arb(quickConfig(false));

    // 只有一帧是 1.0s 的有效检测，1.4s 时已超过 300ms
    auto d = arb.step(1.0, lane(true, 1.0), lane(false, 0.0));
    EXPECT_EQ(d.mode, FusionMode::kSingleTele);

    d = arb.step(1.4, lane(true, 1.0), lane(false, 0.0));
    EXPECT_EQ(d.mode, FusionMode::kCoasting);
    EXPECT_TRUE(d.hold_last_error);
}

TEST(FusionArbiterTest, HysteresisRequiresConsecutiveFrames) {
    FusionArbiterConfig cfg = quickConfig(false);
    cfg.hysteresis_frames = 3;
    FusionArbiter arb(cfg);

    // 初始 NO_DATA -> DUAL：前两帧不切换，第三帧确认
    EXPECT_EQ(arb.step(1.00, lane(true, 1.00), lane(true, 1.00)).mode, FusionMode::kNoData);
    EXPECT_EQ(arb.step(1.01, lane(true, 1.01), lane(true, 1.01)).mode, FusionMode::kNoData);
    auto d = arb.step(1.02, lane(true, 1.02), lane(true, 1.02));
    EXPECT_EQ(d.mode, FusionMode::kDualFused);
    EXPECT_TRUE(d.changed);

    // DUAL -> SINGLE_TELE：单帧丢失不切换
    EXPECT_EQ(arb.step(1.03, lane(true, 1.03), lane(false, 1.02)).mode, FusionMode::kDualFused);
    EXPECT_EQ(arb.step(1.04, lane(true, 1.04), lane(false, 1.02)).mode, FusionMode::kDualFused);
    d = arb.step(1.05, lane(true, 1.05), lane(false, 1.02));
    EXPECT_EQ(d.mode, FusionMode::kSingleTele);
    EXPECT_TRUE(d.changed);
}

TEST(FusionArbiterTest, MidSwitchRecoveryDoesNotChangeMode) {
    FusionArbiterConfig cfg = quickConfig(false);
    cfg.hysteresis_frames = 3;
    FusionArbiter arb(cfg);

    ASSERT_EQ(arb.step(1.00, lane(true, 1.00), lane(true, 1.00)).mode, FusionMode::kNoData);
    ASSERT_EQ(arb.step(1.01, lane(true, 1.01), lane(true, 1.01)).mode, FusionMode::kNoData);
    ASSERT_EQ(arb.step(1.02, lane(true, 1.02), lane(true, 1.02)).mode, FusionMode::kDualFused);

    // 丢宽焦两帧后又恢复：计数被清零，不应切到 SINGLE_TELE
    EXPECT_EQ(arb.step(1.03, lane(true, 1.03), lane(false, 1.02)).mode, FusionMode::kDualFused);
    EXPECT_EQ(arb.step(1.04, lane(true, 1.04), lane(false, 1.02)).mode, FusionMode::kDualFused);
    EXPECT_EQ(arb.step(1.05, lane(true, 1.05), lane(true, 1.05)).mode, FusionMode::kDualFused);
    EXPECT_EQ(arb.step(1.06, lane(true, 1.06), lane(false, 1.06)).mode, FusionMode::kDualFused);
}

TEST(FusionArbiterTest, MappingCalibratedUpdatedAtRuntime) {
    FusionArbiter arb(quickConfig(false));
    auto d = arb.step(1.0, lane(true, 1.0), lane(true, 1.0));
    EXPECT_FALSE(d.use_wide);

    FusionArbiterConfig cfg = quickConfig(true);
    arb.setConfig(cfg);
    d = arb.step(1.1, lane(true, 1.1), lane(true, 1.1));
    EXPECT_TRUE(d.use_wide);
}

}  // namespace