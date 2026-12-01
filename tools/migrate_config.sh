#!/bin/bash
# 一次性迁移脚本：升级到"配置分层"之后，把板子上现场改过的参数搬到运行时覆盖层。
#
# 以前调参 SAVE 直接改包内 params.yaml（colcon build 一跑就被覆盖）；现在 SAVE 写
# $DART_CONFIG_DIR/params_runtime.yaml。这个脚本从**正在运行的节点**把当前生效值 dump 下来，
# 过滤成注册表里的键，double 参数补上小数点，写成运行时覆盖层，之后打包默认值随便更新。
#
# 用法（节点在跑的时候执行一次即可）：
#   bash tools/migrate_config.sh                 # 工作区由脚本位置推断，输出到 <工作区>/config_runtime/
#   DART_CONFIG_DIR=/somewhere bash tools/migrate_config.sh
#   bash tools/migrate_config.sh --dry-run       # 只打印不写文件
#
# 不会改 params.yaml / camera_params.yaml 本身。想回到默认就把生成的两个文件删掉。
set -e

DRY_RUN=0
[[ "${1:-}" == "--dry-run" ]] && DRY_RUN=1

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -f "$ROOT/install/setup.bash" ]]; then
  WORKSPACE_DIR="$ROOT"
elif [[ -n "${WORKSPACE_DIR:-}" && -f "$WORKSPACE_DIR/install/setup.bash" ]]; then
  :
else
  echo "找不到工作区（install/setup.bash），请先 colcon build 或设置 WORKSPACE_DIR" >&2
  exit 1
fi

export DART_CONFIG_DIR="${DART_CONFIG_DIR:-$WORKSPACE_DIR/config_runtime}"

source /opt/ros/humble/setup.bash
source "$WORKSPACE_DIR/install/setup.bash"

mkdir -p "$DART_CONFIG_DIR/presets"

# 注册表里的 double 参数（与 src/yq_dart_aim/src/param_registry.cpp 保持一致）。
# yaml 里写成整数字面量会被 rclcpp 声明成 INTEGER，之后 SET/param set 都会被拒。
DOUBLE_KEYS="min_area max_area p_err offset_y offset_0_0 offset_0_1 offset_0_2 offset_0_3 \
offset_1_0 offset_1_1 offset_1_2 offset_1_3 offset_2_0 offset_2_1 offset_2_2 offset_2_3 gain"

echo "== 1/2 dump /dart_aim_node 参数"
if ! timeout 10 ros2 param dump /dart_aim_node > /tmp/dart_aim_params.dump.yaml 2>/dev/null; then
  echo "   /dart_aim_node 不在线，跳过（先把视觉栈跑起来再执行本脚本）"
  SKIP_DART=1
else
  SKIP_DART=0
fi

echo "== 2/2 dump /hik_camera 参数"
if ! timeout 10 ros2 param dump /hik_camera > /tmp/hik_camera_params.dump.yaml 2>/dev/null; then
  echo "   /hik_camera 不在线，跳过"
  SKIP_CAM=1
else
  SKIP_CAM=0
fi

DOUBLE_KEYS="$DOUBLE_KEYS" DART_CONFIG_DIR="$DART_CONFIG_DIR" DRY_RUN="$DRY_RUN" \
SKIP_DART="${SKIP_DART:-1}" SKIP_CAM="${SKIP_CAM:-1}" python3 - <<'PY'
import os, re, sys

config_dir = os.environ["DART_CONFIG_DIR"]
dry = os.environ["DRY_RUN"] == "1"
double_keys = set(os.environ["DOUBLE_KEYS"].split())
tunable_keep = {  # 运行时覆盖层只放"现场会调"的键；路径/端口/话题/模型名这些留在 params.yaml
    "h_min","h_max","s_min","s_max","v_min","v_max",
    "morph_kernel_size","morph_dilate_kernel_size","min_area","max_area",
    "p_err","offset_y","use_model","conf_threshold","model_nms_threshold",
    "model_input_width","model_input_height","model_default_target","model_result_max_age_ms",
    "ort_threads","crop_width","crop_height","use_serial","publish_debug_image",
    "publish_compressed_mask","enable_record","debug_max_fps","serial_rx_timeout_ms",
    "exposure_time","gain",
}
tunable_keep |= {f"offset_{t}_{d}" for t in range(3) for d in range(4)}
cam_keep = {"exposure_time", "gain", "acquisition_fps", "publish_fps", "jpeg_quality"}

def parse_dump(path):
    """解析 `ros2 param dump` 的输出：只认 '  ros__parameters:' 下缩进 >=4 的 'key: value' 行"""
    items, inside = [], False
    with open(path, encoding="utf-8") as f:
        for raw in f:
            if not raw.strip() or raw.lstrip().startswith("#"):
                continue
            indent = len(raw) - len(raw.lstrip(" "))
            line = raw.strip()
            if not inside:
                if line == "ros__parameters:":
                    inside = True
                continue
            if indent < 4:          # 新的顶层/二级键，块结束
                inside = False
                continue
            key, _, val = line.partition(":")
            items.append((key.strip(), val.strip()))
    return items

def norm_value(key, val):
    if val.startswith("["):                       # 数组原样保留
        return val
    if key in double_keys and re.fullmatch(r"-?\d+", val):
        return val + ".0"                          # 130 -> 130.0
    return val

def emit(title, section, items, keep, out_name):
    picked = [(k, norm_value(k, v)) for k, v in items if k in keep]
    out_path = os.path.join(config_dir, out_name)
    lines = [f"# {title}",
             "# 由 tools/migrate_config.sh 从运行中的节点 dump 生成；之后调参 SAVE 会覆盖它。",
             "# 删掉本文件即回到打包默认值（params.yaml / camera_params.yaml）。",
             f"{section}:",
             "  ros__parameters:"]
    for k, v in picked:
        lines.append(f"    {k}: {v}")
    text = "\n".join(lines) + "\n"
    print(f"   -> {out_path}  ({len(picked)} 项)")
    if dry:
        print(text)
        return
    with open(out_path, "w", encoding="utf-8") as f:
        f.write(text)

if os.environ["SKIP_DART"] == "0":
    items = parse_dump("/tmp/dart_aim_params.dump.yaml")
    emit("dart_aim_node 运行时覆盖层（$DART_CONFIG_DIR/params_runtime.yaml）", "dart_aim_node", items,
         tunable_keep, "params_runtime.yaml")
if os.environ["SKIP_CAM"] == "0":
    items = parse_dump("/tmp/hik_camera_params.dump.yaml")
    emit("hik_camera 运行时覆盖层（$DART_CONFIG_DIR/camera_params_runtime.yaml）", "hik_camera", items,
         cam_keep, "camera_params_runtime.yaml")
PY

echo
echo "完成。restart 后生效：sudo systemctl restart rm.service"
echo "回到默认：rm $DART_CONFIG_DIR/params_runtime.yaml $DART_CONFIG_DIR/camera_params_runtime.yaml"
