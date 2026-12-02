// 参数注册表：名字唯一、范围合理、默认值能按声明类型解析、与 params.yaml 的关键键对得上
#include <gtest/gtest.h>

#include <set>
#include <string>

#include "yq_dart_aim/param_registry.hpp"
#include "yq_dart_aim/param_tuner.hpp"

using namespace yq_dart_aim;

TEST(ParamRegistry, NamesUniqueAndNonEmpty) {
  std::set<std::string> seen;
  for (const auto& p : paramRegistry()) {
    EXPECT_TRUE(p.name != nullptr && p.name[0] != '\0');
    EXPECT_TRUE(seen.insert(p.name).second) << "重复的参数名: " << p.name;
    EXPECT_NE(p.label, nullptr);
    EXPECT_NE(p.group, nullptr);
    EXPECT_NE(p.desc, nullptr);
    EXPECT_NE(paramGroupLabel(p.group), nullptr);
    // model_path 是通用覆盖路径，空串=按后端用 model_path_cpu/bpu，属合法默认
    if (std::string(p.name) == "model_path") {
      EXPECT_NE(p.def, nullptr);
    } else {
      EXPECT_TRUE(p.def != nullptr && p.def[0] != '\0') << p.name << " 缺默认值";
    }
  }
  EXPECT_GE(paramRegistry().size(), 40u);
}

TEST(ParamRegistry, FindParam) {
  EXPECT_NE(findParam("p_err"), nullptr);
  EXPECT_NE(findParam("exposure_time"), nullptr);
  EXPECT_EQ(findParam("no_such_param"), nullptr);
}

TEST(ParamRegistry, RangeSanity) {
  for (const auto& p : paramRegistry()) {
    if (p.type == ParamType::kInt || p.type == ParamType::kDouble) {
      // min <= max；min==max==0 表示"不校验"（波特率这类枚举值）
      EXPECT_TRUE(p.min <= p.max) << p.name;
    }
    if (p.type == ParamType::kBool) {
      EXPECT_EQ(p.min, 0.0);
      EXPECT_EQ(p.max, 1.0);
    }
  }
  const auto* h = findParam("h_min");
  ASSERT_NE(h, nullptr);
  EXPECT_EQ(h->min, 0.0);
  EXPECT_EQ(h->max, 180.0);
}

TEST(ParamRegistry, ParamInRange) {
  const auto* p_err = findParam("p_err");
  ASSERT_NE(p_err, nullptr);
  EXPECT_TRUE(paramInRange(*p_err, 1.0));
  EXPECT_FALSE(paramInRange(*p_err, 0.05));
  EXPECT_FALSE(paramInRange(*p_err, 51.0));

  // 零范围 = 不校验
  const auto* rate = findParam("bound_rate");
  ASSERT_NE(rate, nullptr);
  EXPECT_DOUBLE_EQ(rate->min, 0.0);
  EXPECT_DOUBLE_EQ(rate->max, 0.0);
  EXPECT_TRUE(paramInRange(*rate, 9600));
  EXPECT_TRUE(paramInRange(*rate, 921600));

  // bool / string 恒为合法
  const auto* port = findParam("usart_port");
  ASSERT_NE(port, nullptr);
  EXPECT_TRUE(paramInRange(*port, -1.0));
}

TEST(ParamRegistry, NonTunableAreOnlyPathsPortsTopics) {
  std::set<std::string> expected_non_tunable = {
      "bound_rate", "usart_port", "tune_port", "tune_baud", "image_topic",
      "image_topic_compressed", "model_path", "model_path_cpu", "model_path_bpu", "infer_backend",
      "camera_node", "detection_topic", "mcu_state_topic",
  };
  for (const auto& p : paramRegistry()) {
    if (!p.tunable) {
      EXPECT_EQ(expected_non_tunable.count(p.name), 1u) << p.name << " 不应被标成 non-tunable";
    }
  }
  // 所有的 offset_*/hsv/morphology/target 参数必须可调
  for (const auto& p : paramRegistry()) {
    if (p.group == std::string("hsv") || p.group == std::string("coordinate")) {
      EXPECT_TRUE(p.tunable) << p.name;
    }
  }
}

TEST(ParamRegistry, DefaultsParseAsDeclaredType) {
  for (const auto& p : paramRegistry()) {
    const ParamValue::Type t = (p.type == ParamType::kInt)    ? ParamValue::Type::kInt
                               : (p.type == ParamType::kDouble) ? ParamValue::Type::kDouble
                               : (p.type == ParamType::kBool)   ? ParamValue::Type::kBool
                                                                : ParamValue::Type::kString;
    bool ok = false;
    const auto v = ParamValue::fromString(p.def, t, &ok);
    EXPECT_TRUE(ok) << p.name << " 默认值 " << p.def << " 解析失败";
    if (ok && (t == ParamValue::Type::kInt || t == ParamValue::Type::kDouble)) {
      const double num = (t == ParamValue::Type::kInt) ? static_cast<double>(v.i) : v.d;
      EXPECT_TRUE(paramInRange(p, num)) << p.name << " 默认值 " << p.def << " 不在自己范围内";
    }
  }
  // 与 config/params.yaml 对齐的几个关键默认值
  EXPECT_STREQ(findParam("debug_max_fps")->def, "10");
  EXPECT_DOUBLE_EQ(findParam("min_area")->min, 0.0);
  EXPECT_DOUBLE_EQ(findParam("min_area")->max, 50.0);
}
