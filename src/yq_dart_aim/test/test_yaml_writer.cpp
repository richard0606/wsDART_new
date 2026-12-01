// yaml_writer：整文件生成、就地替换保留注释、double 带小数点、备份、字符串转义
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "yq_dart_aim/yaml_writer.hpp"

using namespace yq_dart_aim;
namespace fs = std::filesystem;

namespace {

std::string readFile(const std::string& p) {
  std::ifstream f(p);
  return std::string((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

void writeFile(const std::string& p, const std::string& s) {
  std::ofstream f(p, std::ios::trunc);
  f << s;
}

class YamlWriterTest : public ::testing::Test {
protected:
  void SetUp() override {
    dir_ = fs::temp_directory_path() / "yq_dart_aim_yaml_test";
    fs::remove_all(dir_);
    fs::create_directories(dir_);
  }
  void TearDown() override { fs::remove_all(dir_); }
  fs::path dir_;
};

}  // namespace

TEST_F(YamlWriterTest, FormatValue) {
  EXPECT_EQ(formatYamlValue(YamlValue::makeInt(42)), "42");
  EXPECT_EQ(formatYamlValue(YamlValue::makeDouble(130.0)), "130.0");  // 整数值的 double 必须带小数点
  EXPECT_EQ(formatYamlValue(YamlValue::makeDouble(0.5)), "0.5");
  EXPECT_EQ(formatYamlValue(YamlValue::makeDouble(1e-7)), "1e-07");
  EXPECT_EQ(formatYamlValue(YamlValue::makeBool(true)), "true");
  EXPECT_EQ(formatYamlValue(YamlValue::makeString("/dev/ttyS1")), "/dev/ttyS1");
  EXPECT_EQ(formatYamlValue(YamlValue::makeString("a: b")), "\"a: b\"");
  EXPECT_EQ(formatYamlValue(YamlValue::makeString("")), "\"\"");
  EXPECT_EQ(formatYamlValue(YamlValue::makeString("say \"hi\"")), "\"say \\\"hi\\\"\"");
}

TEST_F(YamlWriterTest, WriteYamlFileCreatesDirsAndReadsBack) {
  const std::string path = (dir_ / "sub" / "params_runtime.yaml").string();
  std::string err;
  const std::vector<std::pair<std::string, YamlValue>> vals = {
      {"max_area", YamlValue::makeDouble(130.0)},
      {"use_model", YamlValue::makeBool(true)},
      {"usart_port", YamlValue::makeString("/dev/ttyS1")},
      {"debug_max_fps", YamlValue::makeInt(10)},
  };
  EXPECT_TRUE(writeYamlFile(path, "dart_aim_node", {"调参 SAVE 自动生成", ""}, vals, &err)) << err;

  std::string v;
  ASSERT_TRUE(readYamlValue(path, "dart_aim_node", "max_area", &v));
  EXPECT_EQ(v, "130.0");
  ASSERT_TRUE(readYamlValue(path, "dart_aim_node", "use_model", &v));
  EXPECT_EQ(v, "true");
  ASSERT_TRUE(readYamlValue(path, "dart_aim_node", "usart_port", &v));
  EXPECT_EQ(v, "/dev/ttyS1");
  EXPECT_FALSE(readYamlValue(path, "dart_aim_node", "not_there", &v));
  // 带尾冒号的 section 名也要能认
  EXPECT_TRUE(readYamlValue(path, "dart_aim_node:", "usart_port", &v));
  EXPECT_EQ(v, "/dev/ttyS1");
  const auto keys = listYamlKeys(path, "dart_aim_node");
  // "  ros__parameters:" 也在该 section 下，会被一并列出（它是缩进的 key: 行）
  ASSERT_EQ(keys.size(), 5u);
  EXPECT_EQ(keys[0], "ros__parameters");
  EXPECT_EQ(keys[1], "max_area");
  EXPECT_EQ(keys[4], "debug_max_fps");

  // 再写一次：旧文件要备份成 .bak
  EXPECT_TRUE(writeYamlFile(path, "dart_aim_node", {"第二次"}, {{"max_area", YamlValue::makeDouble(99.0)}}, &err)) << err;
  EXPECT_TRUE(fs::exists(path + ".bak"));
  ASSERT_TRUE(readYamlValue(path, "dart_aim_node", "max_area", &v));
  EXPECT_EQ(v, "99.0");
}

TEST_F(YamlWriterTest, UpdateYamlKeepsCommentsAndOrder) {
  const std::string path = (dir_ / "params.yaml").string();
  writeFile(path,
            "# 顶部说明\n"
            "dart_aim_node:\n"
            "  ros__parameters:\n"
            "    max_area: 130.0   # 最大面积\n"
            "    use_model: false\n"
            "    usart_port: /dev/ttyS1\n"
            "\n"
            "hik_camera:\n"
            "  ros__parameters:\n"
            "    gain: 8.0\n");
  std::string err;
  const std::vector<std::pair<std::string, YamlValue>> vals = {
      {"max_area", YamlValue::makeDouble(120.0)},
      {"p_err", YamlValue::makeDouble(2.0)},  // 不存在 -> 追加到 section 块末尾
  };
  EXPECT_TRUE(updateYamlFile(path, "dart_aim_node", vals, &err)) << err;

  const std::string content = readFile(path);
  // 行尾注释保留（值与注释之间规整为一个空格）
  EXPECT_NE(content.find("max_area: 120.0 # 最大面积"), std::string::npos);
  EXPECT_NE(content.find("use_model: false"), std::string::npos);
  // 新键追加在 dart_aim_node 块里（hik_camera 之前），不会串到别的 section
  const size_t pos_perr = content.find("    p_err: 2.0");
  const size_t pos_hik = content.find("hik_camera");
  ASSERT_NE(pos_perr, std::string::npos);
  EXPECT_LT(pos_perr, pos_hik);
  // 备份存在
  EXPECT_TRUE(fs::exists(path + ".bak"));
  std::string v;
  EXPECT_TRUE(readYamlValue(path, "dart_aim_node", "p_err", &v));
  EXPECT_EQ(v, "2.0");
  EXPECT_TRUE(readYamlValue(path, "hik_camera", "gain", &v));
  EXPECT_EQ(v, "8.0");
}

TEST_F(YamlWriterTest, UpdateMissingFileFails) {
  std::string err;
  EXPECT_FALSE(updateYamlFile((dir_ / "nope.yaml").string(), "x:", {{"a", YamlValue::makeInt(1)}}, &err));
  EXPECT_FALSE(err.empty());
}
