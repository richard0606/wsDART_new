#pragma once

#include <map>
#include <string>
#include <vector>

namespace yq_dart_aim {

// yaml 写回的两种模式：
//
// 1) updateYamlFile —— "外科手术式"就地替换：只改指定 key 那一行的值，其余内容
//    （含注释、顺序、空行）原样保留。给安装目录下只读的 params.yaml 之外
//    还有可写副本的场合用（例如 $DART_CONFIG_DIR/params_runtime.yaml 已存在时）。
//
// 2) writeYamlFile —— 整文件生成：按注册表顺序把 section 下的全部 key 写一遍，
//    文件头放一段注释（说明这是什么文件、谁写的、怎么删）。
//    调参 SAVE 的目标就是它：$DART_CONFIG_DIR/params_runtime.yaml（见 dart_aim_node）。
//
// 为什么不用 YAML 库：这两个文件结构固定（两层缩进的扁平 map），
// 手写行处理反而更安全——不会像 yaml.dump 那样把注释和排版全部重排。
// 写入前会自动生成 .bak 备份（已存在文件时）。

// 一条待写入的键值。value 按类型格式化：
//   kInt/kDouble -> 数值；kBool -> true/false；kString -> 原样(需带引号则加)
struct YamlValue {
    enum class Kind { kInt, kDouble, kBool, kString } kind = Kind::kDouble;
    double num = 0.0;
    bool flag = false;
    std::string str;

    static YamlValue makeInt(long long v) {
        YamlValue y; y.kind = Kind::kInt; y.num = static_cast<double>(v); return y;
    }
    static YamlValue makeDouble(double v) {
        YamlValue y; y.kind = Kind::kDouble; y.num = v; return y;
    }
    static YamlValue makeBool(bool v) {
        YamlValue y; y.kind = Kind::kBool; y.flag = v; return y;
    }
    static YamlValue makeString(std::string v) {
        YamlValue y; y.kind = Kind::kString; y.str = std::move(v); return y;
    }
};

// 把 YamlValue 格式化成 YAML 标量文本（double 保证带小数点，见 .cpp 里的说明）
std::string formatYamlValue(const YamlValue& v);

// 把 keys 写回 yaml_path（就地替换模式）。
//   section：顶层节点名，如 "dart_aim_node"（带不带尾冒号都行）
//   - key 已存在：只替换那一行的值
//   - key 不存在：追加到 section 指定的缩进块末尾
// 返回 true 表示文件写入成功；失败原因写入 error。
bool updateYamlFile(const std::string& yaml_path, const std::string& section,
                    const std::vector<std::pair<std::string, YamlValue>>& values,
                    std::string* error);

// 整文件写入（生成模式）：
//   path    : 目标文件；父目录不存在会自动创建（-p）
//   section : 顶层节点名，如 "dart_aim_node"（写成 ros2 params 文件的 "dart_aim_node:" 块）
//   header  : 文件头注释（每行以 "# " 开头；空行原样）
//   values  : 按顺序写出的键值
// 已存在的目标文件先备份成 .bak；返回 false 时 error 带原因。
bool writeYamlFile(const std::string& path, const std::string& section,
                    const std::vector<std::string>& header,
                    const std::vector<std::pair<std::string, YamlValue>>& values,
                    std::string* error);

// 读一个键的原始值文本（去掉行尾空白）。找不到返回 false。
bool readYamlValue(const std::string& yaml_path, const std::string& section,
                   const std::string& key, std::string* out);

// 列出某 section 下所有 key（保持文件里的顺序；含 "ros__parameters" 这一级）
std::vector<std::string> listYamlKeys(const std::string& yaml_path,
                                      const std::string& section);

}  // namespace yq_dart_aim
