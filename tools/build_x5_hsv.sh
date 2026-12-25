#!/bin/bash
# RDK X5 板端纯 HSV 色块构建（不编译/不链接任何模型推理后端）
#
# 为什么单独一个脚本：
#   - X5 单相机 12mm 不使用模型识别（config/profiles/board.yaml 把 use_model 覆盖为 false），
#     只跑传统 HSV 色块 + 形态学，不需要 BPU / ONNX Runtime / OpenVINO / OpenCV DNN；
#   - 四个后端全部显式关闭后，dart_aim_node 不再链接 libdnn.so / libonnxruntime.so /
#     libopencv_dnn.so / libopenvino.so，板上缺这些推理库也能启动；
#   - 误设 use_model=true 时节点会明确报错“没有可用后端”并退回 HSV，不会崩。
#
# 注意：只重编 yq_dart_aim（hik_camera 相机驱动与模型无关）。
#       首次部署/驱动有改动时照常 colcon build 编全包；之后用本脚本重编算法包即可。
# 用法：在板端工作区根目录执行  bash tools/build_x5_hsv.sh
set -e

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "找不到 /opt/ros/humble/setup.bash（需要在 RDK X5 ROS2 Humble 环境执行）" >&2
  exit 1
fi
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

# 删掉本包旧构建目录：避免上一轮（带 BPU/ORT）的 CMakeCache 残留旧后端链接项。
# 只删 yq_dart_aim，不动 install/hik_camera 与工作区其他包。
rm -rf build/yq_dart_aim install/yq_dart_aim

colcon build --packages-select yq_dart_aim --cmake-args \
  -DDART_ENABLE_BPU=OFF \
  -DDART_ENABLE_ORT=OFF \
  -DDART_ENABLE_OPENVINO=OFF \
  -DDART_ENABLE_DNN=OFF

echo
echo "完成。检查二进制不依赖任何模型推理库："
if ldd install/yq_dart_aim/lib/yq_dart_aim/dart_aim_node | grep -Ei "libdnn|onnxruntime|openvino|opencv_dnn"; then
  echo "  ✗ 仍存在模型推理库依赖，编译参数未生效！" >&2
  exit 1
else
  echo "  ✓ 无模型推理库依赖（纯 HSV 色块构建）"
fi
echo
echo "重启服务生效：sudo systemctl restart rm.service"
