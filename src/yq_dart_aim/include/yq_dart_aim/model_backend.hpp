#pragma once

#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace yq_dart_aim {

// 推理后端
// 编译期由 CMake 决定哪些后端可用（DART_ENABLE_BPU / ORT / DNN，默认自动探测），
// 运行期由 infer_backend 参数在已编译进来的后端之间切换
enum class InferBackend {
    kCpu,       // ONNX Runtime，CPU 推理，跑切好的 .onnx
    kBpu,       // hobot_dnn，RDK X5 BPU 加速，跑量化好的 .bin
    kDnn,       // OpenCV DNN，跑 .onnx（备选，比 ONNX Runtime 慢）
    kOpenvino,  // OpenVINO，Intel CPU/iGPU 加速，跑切好的 .onnx
};

// 该后端是否被编译进本程序（依赖没找到时为 false）
bool backendAvailable(InferBackend backend);

// 后端名字（用于日志）
const char* backendName(InferBackend backend);

// 解析 infer_backend 参数：cpu/ort -> kCpu，bpu/hobot_dnn -> kBpu，
// dnn/opencv -> kDnn，openvino/ov -> kOpenvino
bool parseInferBackend(const std::string& text, InferBackend& out);

// 按平台自动选后端：编译期默认可用就用它，否则按 BPU -> OpenVINO -> ORT -> DNN 回退
bool chooseDefaultBackend(InferBackend& out);

// 空字符串 / auto / default 走自动选择，其余同 parseInferBackend。
// 这是节点读取 infer_backend 参数时用的入口（params.yaml 里写 auto 即可跨平台通用）。
bool parseInferBackendOrAuto(const std::string& text, InferBackend& out);

// 模型原始输出张量（尚未解码）
//
// 布局：(1, N, C)，C = 28 = [x1,y1,x2,y2, 12类分数, 4颜色分数, 8关键点]，
// 坐标已经是 letterbox/crop 输入图坐标系下的 xyxy，无需再做 anchor 解码
struct RawOutput {
    const float* data = nullptr;  // 首行首元素
    int n = 0;                    // anchor 数（576x768 下为 9072）
    int c = 0;                    // 每 anchor 通道数（28）
    int row_stride = 0;           // 相邻 anchor 之间跨多少个 float（BPU 对齐后可能 > c）
};

// 各后端的实际实现，由 model_backend_{bpu,ort,dnn}.cpp 提供。
// 只有被 CMake 编进来的后端才有定义，调用前必须先用 backendAvailable() 判断。
namespace impl {
namespace bpu {
bool bpuLoad(const std::string& model_path, int raw_channels, int intraop_threads);
void bpuUnload();
bool bpuInfer(const cv::Mat& bgr_image, RawOutput& raw);
}  // namespace bpu

namespace ort {
bool ortLoad(const std::string& model_path, int raw_channels, int intraop_threads);
void ortUnload();
bool ortInfer(const cv::Mat& bgr_image, RawOutput& raw);
}  // namespace ort

namespace dnn {
bool dnnLoad(const std::string& model_path, int raw_channels, int intraop_threads);
void dnnUnload();
bool dnnInfer(const cv::Mat& bgr_image, RawOutput& raw);
}  // namespace dnn

// 注意：命名空间特意不叫 openvino，避免与全局 ::openvino（OpenVINO 库自身）冲突
namespace ov_impl {
bool ovLoad(const std::string& model_path, int raw_channels, int intraop_threads);
void ovUnload();
bool ovInfer(const cv::Mat& bgr_image, RawOutput& raw);
}  // namespace ov_impl
}  // namespace impl

// 后端分发表：按后端分发到具体实现
//
// raw_channels: 原始输出最后一维的通道数（本模型族固定 28），
//               用于在 (1,N,C) / (1,C,N) 两种布局之间消歧
// intraop_threads: 后端内部线程数，目前只有 CPU(ORT) 后端使用
bool backendLoad(InferBackend backend, const std::string& model_path, int raw_channels,
                 int intraop_threads = 1);
void backendUnload(InferBackend backend);
bool backendInfer(InferBackend backend, const cv::Mat& bgr_image, RawOutput& raw);

}  // namespace yq_dart_aim
