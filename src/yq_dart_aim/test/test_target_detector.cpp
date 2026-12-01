// TargetDetector：current_target 非法不下发、多目标左右选择、启动期单目标等待、面积筛选与质心
#include <gtest/gtest.h>

#include <chrono>
#include <thread>

#include <opencv2/core.hpp>

#include "yq_dart_aim/target_detector.hpp"

using namespace yq_dart_aim;

namespace {

TargetInfo mk(float x, float y) {
  TargetInfo t;
  t.center = cv::Point2f(x, y);
  return t;
}

}  // namespace

TEST(TargetSelect, InvalidTargetNeverAims) {
  TargetDetector d;
  const std::vector<TargetInfo> two = {mk(100, 50), mk(600, 50)};
  EXPECT_EQ(d.selectTarget(two, 0), cv::Point2f(-1, -1));   // 0 = 无目标
  EXPECT_EQ(d.selectTarget(two, -1), cv::Point2f(-1, -1));
  EXPECT_EQ(d.selectTarget(two, 3), cv::Point2f(-1, -1));
  EXPECT_EQ(d.selectTarget({}, 1), cv::Point2f(-1, -1));
}

TEST(TargetSelect, OutpostIsLeftmostBaseIsRightmost) {
  TargetDetector d;
  // 故意乱序给，检验按 x 排序而不是按下标
  const std::vector<TargetInfo> two = {mk(600, 50), mk(100, 50), mk(350, 50)};
  EXPECT_EQ(d.selectTarget(two, 1).x, 100.f);
  EXPECT_EQ(d.selectTarget(two, 2).x, 600.f);
}

TEST(TargetSelect, StartupSingleTargetWaitsThenAccepts) {
  TargetDetector d;
  const std::vector<TargetInfo> one = {mk(300, 50)};
  const auto t0 = std::chrono::steady_clock::now();
  // 启动期只看到一个目标：等待窗口内不下发
  EXPECT_EQ(d.selectTarget(one, 1), cv::Point2f(-1, -1));
  EXPECT_EQ(d.selectTarget(one, 1), cv::Point2f(-1, -1));
  // 等待期内目标短暂丢失也不应重新计时
  EXPECT_EQ(d.selectTarget({}, 1), cv::Point2f(-1, -1));
  std::this_thread::sleep_until(t0 + std::chrono::milliseconds(1150));
  EXPECT_EQ(d.selectTarget(one, 1).x, 300.f);  // 超时后按该目标处理
  // 之后单目标直接处理（启动期已结束）
  EXPECT_EQ(d.selectTarget({mk(400, 50)}, 2).x, 400.f);
}

TEST(TargetSelect, SeeingTwoTargetsEndsStartupWait) {
  TargetDetector d;
  EXPECT_EQ(d.selectTarget({mk(300, 50)}, 1), cv::Point2f(-1, -1));
  EXPECT_EQ(d.selectTarget({mk(100, 50), mk(600, 50)}, 1).x, 100.f);
  // 再回到单目标：立即处理，不再等待
  EXPECT_EQ(d.selectTarget({mk(250, 50)}, 2).x, 250.f);
}

TEST(TargetDetect, AreaFilterAndWeightedCentroid) {
  cv::Mat mask = cv::Mat::zeros(100, 100, CV_8UC1);
  cv::Mat gray(100, 100, CV_8UC1, cv::Scalar(128));
  // 1) 合格目标：10x10 方块 (20..29, 40..49)
  mask(cv::Rect(20, 40, 10, 10)).setTo(255);
  // 2) 太大：30x30
  mask(cv::Rect(60, 10, 30, 30)).setTo(255);
  // 3) 太小：1x1
  mask(cv::Rect(5, 5, 1, 1)).setTo(255);

  TargetDetector d;
  DetectParams p;
  p.min_area = 4.0;
  p.max_area = 130.0;
  const auto res = d.detect(mask, gray, p);
  ASSERT_EQ(res.size(), 1u);
  EXPECT_FLOAT_EQ(res[0].center.x, 24.5f);
  EXPECT_FLOAT_EQ(res[0].center.y, 44.5f);
  EXPECT_EQ(res[0].bbox, (cv::Rect(20, 40, 10, 10)));
  EXPECT_NEAR(res[0].area, 81.0, 1e-6);  // 10x10 实心方块轮廓多边形面积 = 9*9
  EXPECT_EQ(res[0].class_id, -1);
}

TEST(TargetDetect, GrayWeightedCentroidShiftsToBrightSide) {
  cv::Mat mask = cv::Mat::zeros(50, 50, CV_8UC1);
  mask(cv::Rect(10, 10, 10, 10)).setTo(255);
  // 左半暗(10)、右半亮(200)：质心应偏向右侧
  cv::Mat gray(50, 50, CV_8UC1, cv::Scalar(0));
  gray(cv::Rect(10, 10, 5, 10)).setTo(cv::Scalar(10));
  gray(cv::Rect(15, 10, 5, 10)).setTo(cv::Scalar(200));

  TargetDetector d;
  DetectParams p;
  p.min_area = 4.0;
  p.max_area = 130.0;
  const auto res = d.detect(mask, gray, p);
  ASSERT_EQ(res.size(), 1u);
  EXPECT_GT(res[0].center.x, 14.5f);
  EXPECT_FLOAT_EQ(res[0].center.y, 14.5f);
}

TEST(TargetDetect, EmptyMaskGivesNothing) {
  cv::Mat mask = cv::Mat::zeros(64, 64, CV_8UC1);
  cv::Mat gray(64, 64, CV_8UC1, cv::Scalar(255));
  TargetDetector d;
  EXPECT_TRUE(d.detect(mask, gray, DetectParams{}).empty());
}
