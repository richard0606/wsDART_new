#pragma once

#include <string>
#include <vector>

namespace yq_dart_aim {

// 可调参数的元数据
//
// 这是"哪些参数存在、叫什么、什么范围、默认值多少、中文含义"的**唯一数据源**：
//   - dart_aim_node 启动时按它逐个 declare_parameter（yaml 没给值时用 def 兜底）
//   - on_set_parameters 回调按它做范围校验
//   - 串口调参（ParamTuner）用它做校验、给 PC 端回传说明、SAVE 时按它遍历
//   - 启动时对照它警告 yaml 里写错名字的键
//
// def 必须与 config/params.yaml 保持一致；改默认值时两边一起改。
// tunable=false 的参数（路径、话题名、端口）仍会声明，只是不出现在调参菜单里。
enum class ParamType { kInt, kDouble, kBool, kString };

// 参数归属节点：dart_aim_node 本体，或 hik_camera（跨节点，走 ROS 服务代理）
enum class ParamOwner { kDartAim, kHikCamera };

struct ParamMeta {
    const char* name;       // ROS 参数名
    ParamType type;
    double min;             // 校验范围（kBool/kString 忽略）
    double max;
    const char* label;      // 中文显示名，给非技术人员看
    const char* group;      // 分组 id
    const char* desc;       // 一句话说明（怎么调）
    ParamOwner owner;
    const char* def;        // 默认值文本（与 config/params.yaml 一致）
    bool tunable;           // 是否出现在串口调参菜单里
};

// 全部参数。顺序即 PC 端菜单里的显示顺序（按 group 分段）。
const std::vector<ParamMeta>& paramRegistry();

// 按名字查；找不到返回 nullptr
const ParamMeta* findParam(const std::string& name);

// 分组 id -> 中文名
const char* paramGroupLabel(const char* group_id);

// 数值是否落在 [min, max] 内（kBool/kString 恒为 true）
bool paramInRange(const ParamMeta& meta, double value);

}  // namespace yq_dart_aim
