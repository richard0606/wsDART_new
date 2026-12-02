#include <gtest/gtest.h>

#include "yq_dart_aim/kalman_filter.hpp"

namespace {

using yq_dart_aim::KalmanFilter;

// 首次 update 自动初始化：位置直接取量测，速度从 0 开始
TEST(KalmanFilterTest, InitializesFromFirstMeasurement) {
    KalmanFilter kf;
    EXPECT_FALSE(kf.initialized());

    const auto r = kf.update(12.5, 4.0);
    EXPECT_TRUE(kf.initialized());
    EXPECT_TRUE(r.accepted);
    EXPECT_DOUBLE_EQ(kf.x(), 12.5);
    EXPECT_DOUBLE_EQ(kf.vx(), 0.0);
    EXPECT_DOUBLE_EQ(kf.positionVariance(), 4.0);
}

// update 标准 KF 公式：reset(0,4) 后量测 4，增益 = 4/(4+4) = 0.5
TEST(KalmanFilterTest, UpdateMatchesClosedForm) {
    KalmanFilter kf;
    kf.reset(0.0, 4.0);

    const auto r = kf.update(4.0, 4.0);
    EXPECT_TRUE(r.accepted);
    EXPECT_DOUBLE_EQ(r.innovation, 4.0);
    EXPECT_DOUBLE_EQ(r.innovation_var, 8.0);
    EXPECT_DOUBLE_EQ(kf.x(), 2.0);
    EXPECT_DOUBLE_EQ(kf.positionVariance(), 2.0);
}

// predict 的 Q 与 dt clamp：dt=10s 必须等价于 dt=0.5s
TEST(KalmanFilterTest, PredictClampsDtAndAppliesProcessNoise) {
    KalmanFilter a(50.0, 9.0);
    KalmanFilter b(50.0, 9.0);
    a.reset(0.0, 4.0);
    b.reset(0.0, 4.0);

    a.predict(10.0);
    b.predict(0.5);

    // P00 预测 = P00 + dt²*P11（P01=0 起步），再加 Q00 = q*dt³/3
    // reset 后 P11=100，所以 P00 = 4 + 0.25*100 + 50*0.125/3
    EXPECT_NEAR(a.positionVariance(), 4.0 + 0.25 * 100.0 + 50.0 * 0.125 / 3.0, 1e-9);
    EXPECT_NEAR(a.velocityVariance(), 100.0 + 25.0, 1e-9);
    EXPECT_NEAR(a.positionVariance(), b.positionVariance(), 1e-12);
    EXPECT_NEAR(a.velocityVariance(), b.velocityVariance(), 1e-12);
}

// predict 必须把速度传播到位置：x' = x + vx*dt
TEST(KalmanFilterTest, PredictPropagatesVelocity) {
    KalmanFilter kf;
    kf.reset(0.0, 4.0);
    kf.predict(0.2);
    ASSERT_TRUE(kf.update(10.0, 4.0).accepted);

    const double x1 = kf.x();
    const double vx1 = kf.vx();
    ASSERT_GT(vx1, 0.0);

    kf.predict(0.5);
    EXPECT_NEAR(kf.x(), x1 + vx1 * 0.5, 1e-9);
}

// chi² 门限：明显离群的量测必须拒收、计数 +1、状态不变
TEST(KalmanFilterTest, RejectsOutlierByChiSquareGate) {
    KalmanFilter kf(50.0, 9.0);
    kf.reset(0.0, 4.0);
    ASSERT_TRUE(kf.update(0.0, 4.0).accepted);

    const double x_before = kf.x();
    const double p_before = kf.positionVariance();
    const auto r = kf.update(100.0, 4.0);

    EXPECT_FALSE(r.accepted);
    EXPECT_GT(r.mahalanobis_sq, 9.0);
    EXPECT_DOUBLE_EQ(kf.x(), x_before);
    EXPECT_DOUBLE_EQ(kf.positionVariance(), p_before);
    EXPECT_EQ(kf.rejectedCount(), 1);
}

// 门限可运行期放宽：同一帧在 gate 放大后应被接收
TEST(KalmanFilterTest, GateIsRuntimeAdjustable) {
    KalmanFilter kf(50.0, 9.0);
    kf.reset(0.0, 4.0);
    ASSERT_TRUE(kf.update(0.0, 4.0).accepted);

    EXPECT_FALSE(kf.update(100.0, 4.0).accepted);
    kf.setGateChi2(1e9);
    const auto r = kf.update(100.0, 4.0);
    EXPECT_TRUE(r.accepted);
    EXPECT_EQ(kf.rejectedCount(), 1);
}

// 宽焦映射：z_t = k*z_w + b，R_t = k²*R_w
TEST(KalmanFilterTest, WideMeasurementVarianceScalesByKSquared) {
    EXPECT_DOUBLE_EQ(KalmanFilter::mapWideMeasurement(10.0, 2.0, 3.0), 23.0);
    EXPECT_DOUBLE_EQ(KalmanFilter::mapWideVariance(25.0, 2.0), 100.0);

    // 相同预测协方差下，映射后 R 更大的一路对量测信任更低（位置修正更小）
    KalmanFilter tele(50.0, 9.0);
    KalmanFilter wide(50.0, 9.0);
    tele.reset(0.0, 4.0);
    wide.reset(0.0, 4.0);
    tele.predict(0.1);
    wide.predict(0.1);

    ASSERT_TRUE(tele.update(3.0, 4.0).accepted);
    ASSERT_TRUE(wide.update(3.0, KalmanFilter::mapWideVariance(25.0, 2.0)).accepted);
    EXPECT_LT(wide.x(), tele.x());
}

}  // namespace
// 真实目标跳变被 chi² 门拒收后，膨胀协方差重试应能在几轮内重新捕获，
// 而不是永远卡死在旧位置（锁定=保持语义下这会导致永不解锁）。
TEST(KalmanFilter, RejectedJumpReacquiredAfterInflation) {
  yq_dart_aim::KalmanFilter kf(50.0, 9.0);
  kf.reset(100.0, 4.0);
  for (int i = 0; i < 50; ++i) {
    kf.predict(0.016);
    kf.update(100.0, 4.0);
  }
  const auto r = kf.update(130.0, 4.0);
  EXPECT_FALSE(r.accepted);
  bool ok = false;
  for (int i = 0; i < 20; ++i) {
    kf.inflateCovariance(2.0);
    if (kf.update(130.0, 4.0).accepted) {
      ok = true;
      break;
    }
  }
  EXPECT_TRUE(ok);
  EXPECT_NEAR(kf.x(), 130.0, 5.0);
}