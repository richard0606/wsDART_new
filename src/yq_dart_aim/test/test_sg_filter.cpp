// SGFilter7：常量输入零波动、线性斜坡零滞后（因果 1 阶拟合取最新点）
#include <gtest/gtest.h>

#include <cmath>

#include "yq_dart_aim/sg_filter.hpp"

using namespace yq_dart_aim;

TEST(SgFilter, ConstantInputIsFlat) {
  SGFilter7 f;
  float out = 0.f;
  for (int i = 0; i < 20; ++i) out = f.push(3.0f);
  EXPECT_NEAR(out, 3.0f, 1e-5);
}

TEST(SgFilter, LinearRampHasZeroLag) {
  // x[n] = n：1 阶拟合在最新点的估计应等于当前值（而不是 3 帧前的值）
  SGFilter7 f;
  float out = 0.f;
  for (int i = 0; i < 20; ++i) out = f.push(static_cast<float>(i));
  EXPECT_NEAR(out, 19.0f, 1e-4);
}

TEST(SgFilter, NotReadyBeforeWindowFull) {
  SGFilter7 f;
  for (int i = 0; i < 6; ++i) {
    EXPECT_FALSE(f.isReady());
    EXPECT_FLOAT_EQ(f.push(1.0f), 1.0f);  // 窗口未满直接透传
  }
  EXPECT_FALSE(f.isReady());  // 6 个：还差一个
  f.push(1.0f);               // 第 7 个填满窗口
  EXPECT_TRUE(f.isReady());
}

TEST(SgFilter, ResetClearsHistory) {
  SGFilter7 f;
  for (int i = 0; i < 20; ++i) f.push(100.f);
  f.reset();
  EXPECT_FALSE(f.isReady());
  EXPECT_FLOAT_EQ(f.push(5.f), 5.f);
}

TEST(SgFilter, NoiseGainBelowOne) {
  // 常数 + 周期性抖动：输出幅度应小于输入幅度
  SGFilter7 f;
  float out = 0.f;
  for (int i = 0; i < 40; ++i) out = f.push(10.f + ((i % 2) ? 1.f : -1.f));
  EXPECT_LT(std::abs(out - 10.f), 1.0f);
}
