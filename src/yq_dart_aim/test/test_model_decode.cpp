// ModelDetector::decode 纯函数单测：阈值 / 同类 NMS / 类别映射 / 越界裁剪 / 阈值热更新
#include <gtest/gtest.h>

#include <vector>

#include "yq_dart_aim/model_detector.hpp"

using namespace yq_dart_aim;

namespace {

constexpr int kC = 28;  // 4 box + 12 cls + 4 color + 8 kpt

// 造一行 anchor：box xyxy + 指定类别分数
std::vector<float> makeRow(float x1, float y1, float x2, float y2, int cls, float score) {
  std::vector<float> r(static_cast<size_t>(kC), 0.f);
  r[0] = x1; r[1] = y1; r[2] = x2; r[3] = y2;
  r[4 + cls] = score;
  return r;
}

}  // namespace

TEST(ModelDecode, ClassIdForTargetMapping) {
  EXPECT_EQ(ModelDetector::classIdForTarget(1), model_classes::kOutpostClassId);
  EXPECT_EQ(ModelDetector::classIdForTarget(2), model_classes::kBaseClassId);
  EXPECT_EQ(ModelDetector::classIdForTarget(0), -1);
  EXPECT_EQ(ModelDetector::classIdForTarget(3), -1);
}

TEST(ModelDecode, ThresholdNmsAndMapping) {
  ModelDetector d;
  d.setDecodeParams(0.25f, 0.7f);

  std::vector<std::vector<float>> rows;
  rows.push_back(makeRow(100, 100, 200, 200, model_classes::kBaseClassId, 0.9f));   // 基地，保留
  rows.push_back(makeRow(105, 105, 205, 205, model_classes::kBaseClassId, 0.8f));   // 与上框重叠 -> NMS 抑制
  rows.push_back(makeRow(300, 100, 360, 160, model_classes::kOutpostClassId, 0.3f)); // 前哨站，保留
  rows.push_back(makeRow(400, 100, 460, 160, model_classes::kOutpostClassId, 0.1f)); // 低于阈值 -> 丢弃
  rows.push_back(makeRow(500, 100, 560, 160, 0, 0.95f));                             // 其它类别 s0_o0，保留

  std::vector<float> flat;
  for (const auto& r : rows) flat.insert(flat.end(), r.begin(), r.end());

  RawOutput raw;
  raw.data = flat.data();
  raw.n = static_cast<int>(rows.size());
  raw.c = kC;
  raw.row_stride = kC;

  LetterboxMap map;  // 恒等映射
  map.scale = 1.0f;
  const auto res = d.decode(raw, map, cv::Size(640, 480));

  ASSERT_EQ(res.size(), 3u);
  // 按置信度降序：s0_o0(0.95) -> 基地(0.9) -> 前哨站(0.3)
  EXPECT_EQ(res[0].class_id, 0);
  EXPECT_FLOAT_EQ(res[0].confidence, 0.95f);
  EXPECT_EQ(res[1].class_id, model_classes::kBaseClassId);
  EXPECT_FLOAT_EQ(res[1].confidence, 0.9f);
  EXPECT_FLOAT_EQ(res[1].center.x, 150.f);
  EXPECT_FLOAT_EQ(res[1].center.y, 150.f);
  EXPECT_EQ(res[2].class_id, model_classes::kOutpostClassId);
  EXPECT_EQ(res[2].bbox, (cv::Rect(300, 100, 60, 60)));
}

TEST(ModelDecode, DifferentClassesAreNotSuppressed) {
  ModelDetector d;
  d.setDecodeParams(0.25f, 0.7f);
  std::vector<std::vector<float>> rows;
  rows.push_back(makeRow(100, 100, 200, 200, model_classes::kBaseClassId, 0.9f));
  rows.push_back(makeRow(102, 102, 202, 202, model_classes::kOutpostClassId, 0.8f));  // 同位置但不同类
  std::vector<float> flat;
  for (const auto& r : rows) flat.insert(flat.end(), r.begin(), r.end());
  RawOutput raw;
  raw.data = flat.data();
  raw.n = 2;
  raw.c = kC;
  raw.row_stride = kC;
  LetterboxMap map;
  map.scale = 1.0f;
  EXPECT_EQ(d.decode(raw, map, cv::Size(640, 480)).size(), 2u);
}

TEST(ModelDecode, ThresholdHotUpdateWithoutReload) {
  ModelDetector d;
  d.setDecodeParams(0.25f, 0.7f);
  std::vector<float> flat = makeRow(100, 100, 200, 200, model_classes::kBaseClassId, 0.3f);
  RawOutput raw;
  raw.data = flat.data();
  raw.n = 1;
  raw.c = kC;
  raw.row_stride = kC;
  LetterboxMap map;
  map.scale = 1.0f;
  EXPECT_EQ(d.decode(raw, map, cv::Size(640, 480)).size(), 1u);

  d.setDecodeParams(0.5f, 0.7f);  // 抬高阈值，不重载模型
  EXPECT_TRUE(d.decode(raw, map, cv::Size(640, 480)).empty());
  EXPECT_FLOAT_EQ(d.confThreshold(), 0.5f);
}

TEST(ModelDecode, LetterboxInverseMappingAndClamp) {
  ModelDetector d;
  d.setDecodeParams(0.25f, 0.7f);
  // 1280x720 letterbox 到 768x768：scale=0.6，pad=(0,168)。
  // 原图框 (100,100,200,200) -> 模型域 (60, 228, 120, 288)
  LetterboxMap map;
  map.scale = 0.6f;
  map.pad_x = 0.f;
  map.pad_y = 168.f;
  std::vector<float> flat = makeRow(60, 228, 120, 288, model_classes::kBaseClassId, 0.9f);
  RawOutput raw;
  raw.data = flat.data();
  raw.n = 1;
  raw.c = kC;
  raw.row_stride = kC;
  const auto res = d.decode(raw, map, cv::Size(1280, 720));
  ASSERT_EQ(res.size(), 1u);
  EXPECT_NEAR(res[0].center.x, 150.f, 1e-3);
  EXPECT_NEAR(res[0].center.y, 150.f, 1e-3);
  EXPECT_EQ(res[0].bbox, (cv::Rect(100, 100, 100, 100)));

  // 越界框：中心被夹到图像范围，bbox 被裁到图内
  std::vector<float> bad = makeRow(-500, -500, 5000, 5000, model_classes::kBaseClassId, 0.9f);
  raw.data = bad.data();
  const auto clamped = d.decode(raw, map, cv::Size(1280, 720));
  ASSERT_EQ(clamped.size(), 1u);
  EXPECT_FLOAT_EQ(clamped[0].center.x, 1279.f);
  EXPECT_FLOAT_EQ(clamped[0].center.y, 719.f);
  EXPECT_EQ(clamped[0].bbox, (cv::Rect(0, 0, 1280, 720)));
}

TEST(ModelDecode, InvalidInputGivesEmpty) {
  ModelDetector d;
  LetterboxMap map;
  map.scale = 1.0f;
  RawOutput raw;  // data == nullptr
  EXPECT_TRUE(d.decode(raw, map, cv::Size(640, 480)).empty());
  std::vector<float> flat(10, 0.f);
  raw.data = flat.data();
  raw.n = 1;
  raw.c = 10;  // 通道数不够
  raw.row_stride = 10;
  EXPECT_TRUE(d.decode(raw, map, cv::Size(640, 480)).empty());
}
