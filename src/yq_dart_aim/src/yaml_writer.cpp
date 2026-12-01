#include "yq_dart_aim/yaml_writer.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <sys/stat.h>

namespace fs = std::filesystem;

namespace yq_dart_aim {

namespace {

std::string trim(const std::string& s) {
    size_t b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) return "";
    size_t e = s.find_last_not_of(" \t\r\n");
    return s.substr(b, e - b + 1);
}

// 行首缩进宽度（空格数；tab 记 1）。0 表示顶层行。
size_t indentOf(const std::string& line) {
    size_t n = 0;
    while (n < line.size() && (line[n] == ' ' || line[n] == '\t')) ++n;
    return n;
}

// 顶层 section 名归一化：允许传 "dart_aim_node" 或 "dart_aim_node:"，统一成不带冒号
std::string sectionKey(const std::string& section) {
    std::string s = trim(section);
    while (!s.empty() && s.back() == ':') s.pop_back();
    return s;
}

// 是否是"有内容的行"（非空、非纯注释）
bool isContentLine(const std::string& line) {
    const std::string t = trim(line);
    return !t.empty() && t[0] != '#';
}

std::vector<std::string> readLines(const std::string& path, bool* ok) {
    std::vector<std::string> lines;
    std::ifstream f(path);
    *ok = f.good();
    if (!f.good()) return lines;
    std::string line;
    while (std::getline(f, line)) lines.push_back(line);
    return lines;
}

// 备份：path -> path.bak。文件不存在视为"无需备份"返回 true。
// 以前是拼 shell 调 `cp -f 'x' 'y'`，路径里带单引号就炸，还要依赖 /bin/sh；
// 改用 std::filesystem::copy_file，纯库调用、跨平台、无注入面。
bool backupFile(const std::string& path) {
    std::error_code ec;
    if (!fs::exists(path, ec) || ec) return true;
    const std::string bak = path + ".bak";
    fs::remove(bak, ec);  // copy_file 的 overwrite 语义在各编译器实现上略有差异，先删再拷最稳
    fs::copy_file(path, bak, ec);
    return !ec;
}

bool writeAllLines(const std::string& path, const std::vector<std::string>& lines,
                   std::string* error) {
    std::ofstream out(path, std::ios::trunc);
    if (!out.good()) {
        if (error) *error = "写入失败(无法打开): " + path;
        return false;
    }
    for (const auto& l : lines) out << l << "\n";
    out.flush();
    if (!out.good()) {
        if (error) *error = "写入失败(磁盘满或权限): " + path;
        out.close();
        return false;
    }
    out.close();
    return true;
}

}  // namespace

std::string formatYamlValue(const YamlValue& v) {
    char buf[64];
    switch (v.kind) {
        case YamlValue::Kind::kInt:
            snprintf(buf, sizeof(buf), "%lld", static_cast<long long>(std::llround(v.num)));
            return buf;
        case YamlValue::Kind::kBool:
            return v.flag ? "true" : "false";
        case YamlValue::Kind::kString: {
            std::string s = v.str;
            // 含 YAML 特殊字符/空串要加引号；内部的双引号与反斜杠转义
            bool need_quote = s.empty() ||
                s.find_first_of(":#{}[],&*?|-<>=!%@`\"' \t") != std::string::npos;
            if (!need_quote) return s;
            std::string esc;
            for (char c : s) {
                if (c == '"' || c == '\\') esc.push_back('\\');
                esc.push_back(c);
            }
            return "\"" + esc + "\"";
        }
        case YamlValue::Kind::kDouble:
        default: {
            // 必须保证结果里带小数点，否则 YAML 会把它解析成整数。
            //
            // 实测（rclpy 复现）：max_area 本来声明成 double 参数，
            // 若写回成 "max_area: 130"，下次启动 declare_parameter 会直接抛
            // InvalidParameterTypeException：
            //     Trying to set parameter 'max_area' to '130' of type 'INTEGER',
            //     expecting type 'DOUBLE'
            // 也就是说调参界面里点一次「保存」，节点下次就起不来了 ——
            // 所有整数值的 double 参数（max_area/p_err/offset_* 等）都会中招。
            //
            // 所以 %.9g 之后如果结果里没有 '.'/'e'/'n'(nan)/'i'(inf)，补一个 ".0"。
            snprintf(buf, sizeof(buf), "%.9g", v.num);
            const std::string s = buf;
            if (s.find_first_of(".eEni") == std::string::npos) {
                return s + ".0";
            }
            return s;
        }
    }
}

bool readYamlValue(const std::string& yaml_path, const std::string& section,
                   const std::string& key, std::string* out) {
    bool ok = false;
    auto lines = readLines(yaml_path, &ok);
    if (!ok) return false;

    bool in_section = false;
    const std::string section_prefix = sectionKey(section) + ":";
    for (const auto& raw : lines) {
        if (!isContentLine(raw)) continue;
        const std::string line = trim(raw);
        if (indentOf(raw) == 0) {
            in_section = (line == section_prefix);
            continue;
        }
        if (!in_section) continue;
        size_t colon = line.find(':');
        if (colon == std::string::npos) continue;
        if (trim(line.substr(0, colon)) == key) {
            *out = trim(line.substr(colon + 1));
            return true;
        }
    }
    return false;
}

std::vector<std::string> listYamlKeys(const std::string& yaml_path,
                                      const std::string& section) {
    std::vector<std::string> keys;
    bool ok = false;
    auto lines = readLines(yaml_path, &ok);
    if (!ok) return keys;

    bool in_section = false;
    const std::string section_prefix = sectionKey(section) + ":";
    for (const auto& raw : lines) {
        if (!isContentLine(raw)) continue;
        const std::string line = trim(raw);
        if (indentOf(raw) == 0) {
            in_section = (line == section_prefix);
            continue;
        }
        if (!in_section) continue;
        if (line.rfind("- ", 0) == 0) continue;  // 列表项
        size_t colon = line.find(':');
        if (colon == std::string::npos) continue;
        keys.push_back(trim(line.substr(0, colon)));
    }
    return keys;
}

// 把 values 里的 key 替换成新值；返回命中的下标，未命中的留 npos
size_t replaceKeyIn(std::vector<std::string>& lines, const std::string& section_prefix,
                    const std::string& key, const std::string& formatted) {
    bool in_section = false;
    for (size_t li = 0; li < lines.size(); ++li) {
        const std::string& raw = lines[li];
        if (!isContentLine(raw)) continue;
        const std::string line = trim(raw);
        const size_t ind = indentOf(raw);
        if (ind == 0) {
            // 顶层行：看是不是我们要的 section
            in_section = (line == section_prefix);
            continue;
        }
        if (!in_section) continue;
        if (line.rfind("- ", 0) == 0) continue;  // 列表项
        const size_t colon = line.find(':');
        if (colon == std::string::npos) continue;
        if (trim(line.substr(0, colon)) != key) continue;

        // 保留行尾注释（" # 说明"），只换值；缩进沿用原行
        std::string tail;
        const std::string value_part = line.substr(colon + 1);
        const size_t hash = value_part.find('#');
        if (hash != std::string::npos) tail = " " + trim(value_part.substr(hash));
        lines[li] = raw.substr(0, ind) + key + ": " + formatted + tail;
        return li;
    }
    return std::string::npos;
}

bool updateYamlFile(const std::string& yaml_path, const std::string& section,
                    const std::vector<std::pair<std::string, YamlValue>>& values,
                    std::string* error) {
    bool ok = false;
    auto lines = readLines(yaml_path, &ok);
    if (!ok) {
        if (error) *error = "打不开文件: " + yaml_path;
        return false;
    }
    if (values.empty()) return true;

    const std::string section_prefix = sectionKey(section) + ":";

    // 1) 先全部尝试"就地替换"
    std::vector<std::string> missing;
    for (const auto& kv : values) {
        const std::string formatted = formatYamlValue(kv.second);
        if (replaceKeyIn(lines, section_prefix, kv.first, formatted) ==
            std::string::npos) {
            missing.push_back(kv.first + ": " + formatted);
        }
    }

    // 2) 未命中的追加到 section 块末尾（= 下一个 0 缩进内容行之前；没有则文件末尾）
    if (!missing.empty()) {
        int insert_at = -1;
        bool in_section = false;
        for (size_t li = 0; li < lines.size(); ++li) {
            if (!isContentLine(lines[li])) continue;
            if (indentOf(lines[li]) == 0) {
                const std::string line = trim(lines[li]);
                if (in_section) {
                    insert_at = static_cast<int>(li);
                    break;
                }
                in_section = (line == section_prefix);
            }
        }
        if (insert_at < 0) insert_at = static_cast<int>(lines.size());
        for (const auto& m : missing) lines.insert(lines.begin() + insert_at++, "    " + m);
    }

    if (!backupFile(yaml_path)) {
        if (error) *error = "备份失败: " + yaml_path + ".bak";
        return false;
    }
    return writeAllLines(yaml_path, lines, error);
}

bool writeYamlFile(const std::string& path, const std::string& section,
                    const std::vector<std::string>& header,
                    const std::vector<std::pair<std::string, YamlValue>>& values,
                    std::string* error) {
    std::vector<std::string> lines;
    for (const auto& h : header) {
        lines.push_back(h.empty() ? std::string("#") : ("# " + h));
    }
    if (!header.empty()) lines.emplace_back();
    lines.push_back(sectionKey(section) + ":");
    lines.push_back("  ros__parameters:");
    for (const auto& kv : values) {
        lines.push_back("    " + kv.first + ": " + formatYamlValue(kv.second));
    }

    std::error_code ec;
    const fs::path parent = fs::path(path).parent_path();
    if (!parent.empty() && !fs::exists(parent, ec)) {
        fs::create_directories(parent, ec);
        if (ec) {
            if (error) *error = "创建目录失败: " + parent.string() + " (" + ec.message() + ")";
            return false;
        }
    }
    if (!backupFile(path)) {
        if (error) *error = "备份失败: " + path + ".bak";
        return false;
    }
    return writeAllLines(path, lines, error);
}

}  // namespace yq_dart_aim
