#include "yq_dart_aim/param_registry.hpp"

#include <cstring>

namespace yq_dart_aim {

namespace {

// 分组 id 与中文名
struct GroupMeta {
    const char* id;
    const char* label;
};

const GroupMeta kGroups[] = {
    {"hsv", "HSV 颜色阈值"},
    {"morphology", "形态学处理"},
    {"target", "目标筛选"},
    {"coordinate", "瞄准与偏移"},
    {"camera", "相机参数"},
    {"model", "模型识别"},
    {"system", "系统与调试"},
};

#define DART ParamOwner::kDartAim
#define CAM ParamOwner::kHikCamera
#define T true
#define F false

// {name, type, min, max, label, group, desc, owner, def, tunable}
const std::vector<ParamMeta> kParams = {
    // ── HSV 阈值（传统模式用；模型模式下这些不参与检测）──────────────
    {"h_min", ParamType::kInt, 0, 180, "色相下限", "hsv", "增大可排除更多偏黄色区域", DART, "35", T},
    {"h_max", ParamType::kInt, 0, 180, "色相上限", "hsv", "减小可排除更多偏绿色区域", DART, "80", T},
    {"s_min", ParamType::kInt, 0, 255, "饱和度下限", "hsv", "增大可排除灰色/白色区域", DART, "75", T},
    {"s_max", ParamType::kInt, 0, 255, "饱和度上限", "hsv", "一般保持 255", DART, "255", T},
    {"v_min", ParamType::kInt, 0, 255, "明度下限", "hsv", "增大可排除暗色区域", DART, "50", T},
    {"v_max", ParamType::kInt, 0, 255, "明度上限", "hsv", "减小可排除过曝区域", DART, "255", T},

    // ── 形态学（核大小必须是奇数，回调会拒绝偶数）────────────────────
    {"morph_kernel_size", ParamType::kInt, 1, 21, "开运算核大小", "morphology",
     "去除小噪点，必须是奇数", DART, "3", T},
    {"morph_dilate_kernel_size", ParamType::kInt, 1, 21, "膨胀核大小", "morphology",
     "连接断裂区域，必须是奇数", DART, "5", T},

    // ── 目标筛选 ────────────────────────────────────────────────
    {"min_area", ParamType::kDouble, 0, 50, "最小面积阈值", "target",
     "小于此面积的轮廓当噪点丢弃（HSV 模式）", DART, "4.0", T},
    {"max_area", ParamType::kDouble, 1, 100000, "最大面积阈值", "target",
     "排除大面积背景干扰；长焦光点面积≈短焦×k²，上限需覆盖", DART, "130.0", T},

    // ── 瞄准与偏移 ──────────────────────────────────────────────
    {"p_err", ParamType::kDouble, 0.1, 50, "误差缩放系数", "coordinate",
     "增大更灵敏（适合远距离）", DART, "8.0", T},
    {"offset_y", ParamType::kDouble, -100, 100, "上下偏移(像素)", "coordinate",
     "正值瞄准点下移", DART, "0.0", T},
    {"offset_0_0", ParamType::kDouble, -100, 100, "未指定目标·第0镖", "coordinate", "", DART, "35.0", T},
    {"offset_0_1", ParamType::kDouble, -100, 100, "未指定目标·第1镖", "coordinate", "", DART, "35.0", T},
    {"offset_0_2", ParamType::kDouble, -100, 100, "未指定目标·第2镖", "coordinate", "", DART, "35.0", T},
    {"offset_0_3", ParamType::kDouble, -100, 100, "未指定目标·第3镖", "coordinate", "", DART, "35.0", T},
    {"offset_1_0", ParamType::kDouble, -100, 100, "前哨站·第0镖", "coordinate", "", DART, "35.0", T},
    {"offset_1_1", ParamType::kDouble, -100, 100, "前哨站·第1镖", "coordinate", "", DART, "35.0", T},
    {"offset_1_2", ParamType::kDouble, -100, 100, "前哨站·第2镖", "coordinate", "", DART, "35.0", T},
    {"offset_1_3", ParamType::kDouble, -100, 100, "前哨站·第3镖", "coordinate", "", DART, "35.0", T},
    {"offset_2_0", ParamType::kDouble, -100, 100, "基地·第0镖", "coordinate", "", DART, "12.0", T},
    {"offset_2_1", ParamType::kDouble, -100, 100, "基地·第1镖", "coordinate", "", DART, "29.0", T},
    {"offset_2_2", ParamType::kDouble, -100, 100, "基地·第2镖", "coordinate", "", DART, "34.0", T},
    {"offset_2_3", ParamType::kDouble, -100, 100, "基地·第3镖", "coordinate", "", DART, "30.0", T},

    // ── 相机（跨节点：实际由 hik_camera 节点持有，默认值取自 camera_params.yaml）──
    {"exposure_time", ParamType::kInt, 100, 200000, "曝光时间(微秒)", "camera",
     "增大画面更亮；越大帧率越低", CAM, "10000", T},
    {"gain", ParamType::kDouble, 0, 32, "增益", "camera",
     "增大更亮但噪点变多", CAM, "8.0", T},

    // ── 模型识别 ────────────────────────────────────────────────
    {"use_model", ParamType::kBool, 0, 1, "启用模型识别", "model",
     "开=模型识别，关=传统HSV", DART, "true", T},
    {"conf_threshold", ParamType::kDouble, 0.01, 1.0, "置信度阈值", "model",
     "调低检更多但可能误检（改后立即生效，不重载模型）", DART, "0.25", T},
    {"model_nms_threshold", ParamType::kDouble, 0.1, 1.0, "同类框NMS阈值(IoU)", "model",
     "同类装甲板框重叠超过该值被抑制；0.7=与模型内置NMS一致", DART, "0.7", T},
    {"model_input_width", ParamType::kInt, 64, 2048, "模型输入宽", "model",
     "必须与模型一致（改后重载模型）", DART, "768", T},
    {"model_input_height", ParamType::kInt, 64, 2048, "模型输入高", "model",
     "必须与模型一致（改后重载模型）", DART, "576", T},
    {"model_default_target", ParamType::kInt, 0, 2, "无串口提示时打哪个", "model",
     "1=前哨站 2=基地 0=不瞄准", DART, "2", T},
    {"model_result_max_age_ms", ParamType::kInt, 0, 5000, "模型结果有效期(ms)", "model",
     "0=自动（BPU 250ms / 其它后端不限制）；超过有效期按无目标处理", DART, "0", T},
    {"ort_threads", ParamType::kInt, 1, 16, "ORT线程数", "model",
     "CPU(ONNX Runtime) 后端的推理线程数；板端建议 1，x86 建议 4（改后重载模型）", DART, "1", T},
    {"infer_backend", ParamType::kString, 0, 0, "推理后端", "model",
     "auto / CPU / BPU / OpenVINO / DNN", DART, "auto", F},
    {"model_path", ParamType::kString, 0, 0, "通用模型路径", "model",
     "相对路径按 <包 share>/model/ 解析", DART, "", F},
    {"model_path_cpu", ParamType::kString, 0, 0, "CPU/OpenVINO 模型", "model",
     "切好的 .onnx", DART, "praysky_coord_576x768_cut.onnx", F},
    {"model_path_bpu", ParamType::kString, 0, 0, "BPU 模型", "model",
     "RDK X5 量化 .bin", DART, "praysky_coord_576x768.bin", F},

    // ── 系统与调试 ──────────────────────────────────────────────
    {"crop_width", ParamType::kInt, 320, 1920, "处理宽度(像素)", "system",
     "画面中部截取的宽度（不能超过图像宽）", DART, "1280", T},
    {"crop_height", ParamType::kInt, 240, 1080, "处理高度(像素)", "system",
     "画面中部截取的高度（不能超过图像高）", DART, "720", T},
    {"use_serial", ParamType::kBool, 0, 1, "启用串口(接下位机)", "system",
     "比赛必须开", DART, "true", T},
    {"publish_debug_image", ParamType::kBool, 0, 1, "发布调试图像", "system",
     "关掉可省性能", DART, "true", T},
    {"publish_compressed_mask", ParamType::kBool, 0, 1, "发布压缩mask", "system",
     "仅传统模式有意义", DART, "true", T},
    {"enable_record", ParamType::kBool, 0, 1, "开启录制话题", "system",
     "仅录像时开", DART, "false", T},
    {"debug_max_fps", ParamType::kInt, 1, 120, "调试图上限(fps)", "system",
     "/dart_debug 的 JPEG 发布上限；板端建议 10，x86 可 60", DART, "10", T},
    {"serial_rx_timeout_ms", ParamType::kInt, 200, 10000, "串口无数据告警(ms)", "system",
     "超过该时长没收到下位机包就打告警（端口保持打开，不会重连）", DART, "3000", T},
    {"bound_rate", ParamType::kInt, 0, 0, "串口波特率", "system",
     "与下位机一致；改后需重启（不支持运行期修改）", DART, "115200", F},
    {"usart_port", ParamType::kString, 0, 0, "下位机串口", "system",
     "/dev/ttyACM0 等", DART, "/dev/ttyACM0", F},
    {"tune_port", ParamType::kString, 0, 0, "调参通道", "system",
     "tcp:8766 / 串口设备路径；留空关闭", DART, "tcp:8766", F},
    {"tune_baud", ParamType::kInt, 0, 0, "调参串口波特率", "system", "", DART, "115200", F},
    {"image_topic", ParamType::kString, 0, 0, "raw 图像话题", "system",
     "仅 image_topic_compressed 为空时生效", DART, "/image_raw", F},
    {"image_topic_compressed", ParamType::kString, 0, 0, "JPEG 图像话题", "system",
     "相机端直出 JPEG；留空则退回订阅 raw", DART, "/image_raw/jpeg", F},
    {"camera_node", ParamType::kString, 0, 0, "相机节点名", "system",
     "联动调参的相机节点 FQN；双相机短焦实例设 /wide/hik_camera_wide；改后需重启", DART, "/hik_camera", F},
    {"debug_force_hint", ParamType::kInt, -1, 2, "调试强制目标提示", "system",
     "-1=听 MCU；0/1/2=强制覆盖 enemy 提示（现场无 MCU 配合时验证链路用，生产设 -1）", DART, "-1", T},
    {"hsv_fallback", ParamType::kBool, 0, 1, "模型空帧HSV兜底", "model",
     "模型没选到目标时退到绿色 HSV（本赛季绿色目标不在模型类别时保长焦链路）", DART, "false", T},
    {"detection_topic", ParamType::kString, 0, 0, "检测结果话题", "system",
     "DartDetection 发布话题（绝对名）；双相机由 launch 设为 /tele/detection 或 /wide/detection", DART, "/detection", F},
    {"mcu_state_topic", ParamType::kString, 0, 0, "MCU 状态话题", "system",
     "use_serial=false 时订阅融合节点的 McuState（绝对名）；改后需重启", DART, "/mcu_state", F},
};

#undef T
#undef F
#undef DART
#undef CAM

}  // namespace

const std::vector<ParamMeta>& paramRegistry() {
    return kParams;
}

const ParamMeta* findParam(const std::string& name) {
    for (const auto& p : kParams) {
        if (name == p.name) return &p;
    }
    return nullptr;
}

const char* paramGroupLabel(const char* group_id) {
    for (const auto& g : kGroups) {
        if (std::strcmp(g.id, group_id) == 0) return g.label;
    }
    return group_id;
}

bool paramInRange(const ParamMeta& meta, double value) {
    if (meta.type != ParamType::kInt && meta.type != ParamType::kDouble) return true;
    // min == max == 0 表示"没配范围"（波特率这类只校验合法值的参数）
    if (meta.min == 0.0 && meta.max == 0.0) return true;
    return value >= meta.min && value <= meta.max;
}

}  // namespace yq_dart_aim
