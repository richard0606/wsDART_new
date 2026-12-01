// ParamValue 解析/序列化 + ParamTuner 行协议（不经过串口，直接喂 handleLine）
#include <gtest/gtest.h>

#include <string>

#include "yq_dart_aim/param_tuner.hpp"

using namespace yq_dart_aim;
using PV = ParamValue;

static bool has(const std::string& s, const char* sub) { return s.find(sub) != std::string::npos; }

TEST(ParamValue, FromStringInt) {
  bool ok = false;
  EXPECT_EQ(PV::fromString("3", PV::Type::kInt, &ok).i, 3);
  EXPECT_TRUE(ok);
  EXPECT_EQ(PV::fromString("3.6", PV::Type::kInt, &ok).i, 4);  // 四舍五入
  EXPECT_TRUE(ok);
  EXPECT_EQ(PV::fromString("-7", PV::Type::kInt, &ok).i, -7);
  EXPECT_TRUE(ok);
  PV::fromString("3px", PV::Type::kInt, &ok);
  EXPECT_FALSE(ok);
  PV::fromString("", PV::Type::kInt, &ok);
  EXPECT_FALSE(ok);
}

TEST(ParamValue, FromStringDouble) {
  bool ok = false;
  EXPECT_DOUBLE_EQ(PV::fromString("130", PV::Type::kDouble, &ok).d, 130.0);
  EXPECT_TRUE(ok);
  EXPECT_DOUBLE_EQ(PV::fromString("1e-3", PV::Type::kDouble, &ok).d, 0.001);
  EXPECT_TRUE(ok);
  PV::fromString("1,5", PV::Type::kDouble, &ok);
  EXPECT_FALSE(ok);
}

TEST(ParamValue, FromStringBool) {
  bool ok = false;
  EXPECT_TRUE(PV::fromString("true", PV::Type::kBool, &ok).b);
  EXPECT_TRUE(PV::fromString("1", PV::Type::kBool, &ok).b);
  EXPECT_TRUE(PV::fromString("ON", PV::Type::kBool, &ok).b);
  EXPECT_FALSE(PV::fromString("off", PV::Type::kBool, &ok).b);
  EXPECT_TRUE(ok);
  PV::fromString("maybe", PV::Type::kBool, &ok);
  EXPECT_FALSE(ok);
}

TEST(ParamValue, FromStringStringStripsQuotes) {
  bool ok = false;
  EXPECT_EQ(PV::fromString("\"/dev/ttyS1\"", PV::Type::kString, &ok).s, "/dev/ttyS1");
  EXPECT_TRUE(ok);
  EXPECT_EQ(PV::fromString("/dev/ttyS1", PV::Type::kString, &ok).s, "/dev/ttyS1");
  EXPECT_EQ(PV::fromString("''", PV::Type::kString, &ok).s, "");
}

TEST(ParamValue, ToJson) {
  PV i;
  i.type = PV::Type::kInt;
  i.i = 5;
  EXPECT_EQ(i.toJson(), "5");
  PV b;
  b.type = PV::Type::kBool;
  b.b = true;
  EXPECT_EQ(b.toJson(), "true");
  PV d;
  d.type = PV::Type::kDouble;
  d.d = 130.0;
  EXPECT_EQ(d.toJson(), "130");
  PV s;
  s.type = PV::Type::kString;
  s.s = "a\"b\\c";
  EXPECT_EQ(s.toJson(), "\"a\\\"b\\\\c\"");
}

TEST(ParamValue, JsonEscape) {
  EXPECT_EQ(jsonEscape("plain"), "plain");
  EXPECT_EQ(jsonEscape("a\"b"), "a\\\"b");
  EXPECT_EQ(jsonEscape("a\\b"), "a\\\\b");
  EXPECT_EQ(jsonEscape("a\nb"), "a\\nb");
  EXPECT_EQ(jsonEscape("a\tb"), "a\\tb");
}

TEST(ParamValue, BaudToConstant) {
  EXPECT_NE(baudToConstant(115200), 0);
  EXPECT_NE(baudToConstant(921600), 0);
  EXPECT_EQ(baudToConstant(12345), 0);
}

// ---------------------------------------------------------------- 协议
TEST(TunerProtocol, PingWithoutPort) {
  ParamTuner t;
  const auto r = t.handleLine("ping\r\n");
  EXPECT_TRUE(has(r, "\"ok\":true"));
  EXPECT_TRUE(has(r, "\"proto\":1"));
}

TEST(TunerProtocol, HelpListsCommands) {
  ParamTuner t;
  const auto r = t.handleLine("HELP");
  EXPECT_TRUE(has(r, "PING"));
  EXPECT_TRUE(has(r, "LIST"));
  EXPECT_TRUE(has(r, "SET <名> <值>"));
  EXPECT_TRUE(has(r, "SAVE"));
}

TEST(TunerProtocol, UnknownCommand) {
  ParamTuner t;
  const auto r = t.handleLine("FOO bar");
  EXPECT_TRUE(has(r, "\"ok\":false"));
  EXPECT_TRUE(has(r, "未知命令"));
}

TEST(TunerProtocol, ListSkipsNonTunable) {
  ParamTuner t;  // 没注 getter：value 用默认值，但菜单项应完整
  const auto r = t.handleLine("LIST");
  EXPECT_TRUE(has(r, "\"ok\":true"));
  EXPECT_TRUE(has(r, "\"p_err\""));
  EXPECT_TRUE(has(r, "\"group_label\":\"瞄准与偏移\""));
  EXPECT_FALSE(has(r, "\"usart_port\""));   // non-tunable 不进菜单
  EXPECT_FALSE(has(r, "\"model_path\""));
}

TEST(TunerProtocol, GetWithoutGetterFails) {
  ParamTuner t;
  EXPECT_TRUE(has(t.handleLine("GET nosuch"), "没有这个参数"));
  EXPECT_TRUE(has(t.handleLine("GET p_err"), "读取失败"));
  EXPECT_TRUE(has(t.handleLine("GET"), "用法"));
}

TEST(TunerProtocol, SetRejectsNonTunable) {
  ParamTuner t;
  const auto r = t.handleLine("SET usart_port /dev/ttyS1");
  EXPECT_TRUE(has(r, "\"ok\":false"));
  EXPECT_TRUE(has(r, "不支持运行期修改"));
}

TEST(TunerProtocol, SetRejectsBadFormatAndRange) {
  ParamTuner t;
  EXPECT_TRUE(has(t.handleLine("SET p_err abc"), "值格式不对"));
  EXPECT_TRUE(has(t.handleLine("SET p_err 999"), "超出范围"));
  EXPECT_TRUE(has(t.handleLine("SET h_min 200"), "超出范围"));      // h_min 范围 0~180
  EXPECT_TRUE(has(t.handleLine("SET use_model perhaps"), "值格式不对"));
  EXPECT_TRUE(has(t.handleLine("SET nosuch 1"), "没有这个参数"));
  EXPECT_TRUE(has(t.handleLine("SET"), "用法"));
  EXPECT_TRUE(has(t.handleLine("SET p_err"), "用法"));
}

TEST(TunerProtocol, SetDeferredReturnsEmptyAndSynchronousReadsBack) {
  ParamTuner t;  // 不开串口/TCP，只注入回调
  t.setHandlers(
      [](const std::string& name, PV* out) {
        if (name != "p_err") return false;
        out->type = PV::Type::kDouble;
        out->d = 2.5;
        return true;
      },
      [](const std::string& name, const PV& v, std::string* err, bool* deferred) {
        if (name == "use_model") {
          *deferred = true;  // 模拟节点交给 ROS 异步回调
          return true;
        }
        if (name == "offset_y") {
          *err = "模拟失败";
          return false;
        }
        return v.d >= 2.0 || v.i >= 1;
      },
      nullptr, nullptr, nullptr, nullptr);

  EXPECT_TRUE(has(t.handleLine("GET p_err"), "\"value\":2.5"));
  EXPECT_EQ(t.handleLine("SET use_model true"), "");           // deferred：应答由节点补发
  EXPECT_TRUE(has(t.handleLine("SET offset_y 1"), "模拟失败"));
  EXPECT_TRUE(has(t.handleLine("SET p_err 1.5"), "设置失败"));  // setter 返回 false（<2）
  EXPECT_TRUE(has(t.handleLine("SET p_err 2"), "\"ok\":true,\"name\":\"p_err\",\"value\":2.5"));
}

TEST(TunerProtocol, SaveWithoutSaverFails) {
  ParamTuner t;
  EXPECT_TRUE(has(t.handleLine("SAVE"), "保存失败"));
}

TEST(TunerProtocol, RequestIdEchoedAndAttachedToDeferredReply) {
  ParamTuner t;
  t.setHandlers(
      nullptr,
      [](const std::string& name, const PV& v, std::string* err, bool* deferred) {
        *deferred = true;  // 所有 SET 都走异步，应答由节点 pushReply
        return true;
      },
      nullptr, nullptr, nullptr, nullptr);
  EXPECT_TRUE(has(t.handleLine("PING #7"), "{\"id\":7,\"ok\":true"));
  EXPECT_TRUE(has(t.handleLine("GET p_err #8"), "{\"id\":8,\"ok\":false"));
  EXPECT_EQ(t.handleLine("SET p_err 2.0 #42"), "");  // 异步：先不答
  EXPECT_TRUE(t.takeReplies().empty());
  t.pushReply("{\"ok\":true,\"name\":\"p_err\",\"value\":2.0}");
  const auto replies = t.takeReplies();
  ASSERT_EQ(replies.size(), 1u);
  EXPECT_EQ(replies[0], "{\"id\":42,\"ok\":true,\"name\":\"p_err\",\"value\":2.0}");
  // 不带 id 的请求保持原样（老客户端兼容）
  EXPECT_TRUE(has(t.handleLine("PING"), "{\"ok\":true,\"proto\":1"));
  EXPECT_FALSE(has(t.handleLine("PING"), "\"id\""));
}
