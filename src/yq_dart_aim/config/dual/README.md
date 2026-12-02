# 双相机配置目录（unified.launch.py / dual.launch.py）

本目录存放双相机相关的补充参数。两条启动路径共用相机/短焦基础配置，但定位不同：

| 启动文件 | 定位 | 串口所有者 | 是否融合 |
| --- | --- | --- | --- |
| `launch/unified.launch.py` | **推荐，双相机融合模式**：两路检测交给 `dart_fusion_node` 仲裁后统一下发 | `dart_fusion_node` | 是，发布 `/fusion/status`、`/fusion/tx`，并给 aim 节点提供 `/mcu_state` |
| `launch/dual.launch.py` | **无融合直连模式**：保留旧的双相机并行链路，长焦 aim 独占串口；短焦只做 HSV 检测 | 长焦 `dart_aim_node` | 否，两路各自运行，没有融合仲裁 |

用户手册、模式机、标定和服务切换请看：
[`docs/双相机融合.md`](../../../../docs/双相机融合.md)。

## 文件说明

| 文件 | 用途 |
| --- | --- |
| `aim_wide.yaml` | 短焦算法 `dart_aim_wide` 差异项：`use_model=false`、独立调参端口、`/wide/*` 图像话题 |
| `camera_wide.yaml` | 短焦相机参数补充层：广角 ROI/曝光初值、`serial_number` 留空由 launch 覆盖 |
| `camera_info_wide.yaml` | 短焦相机内参（当前是长焦副本，待现场标定） |
| `README.md` | 本说明 |

融合节点自己的参数在 `config/fusion.yaml`；标定结果可写到
`$DART_CONFIG_DIR/fusion_runtime.yaml`，`unified.launch.py` 启动时会在
`fusion.yaml` 之后叠加该文件。

## 参数分层

### 相机

- 长焦：包内 `camera_params.yaml` → `$DART_CONFIG_DIR/camera_params_runtime.yaml` → 末尾 dict
  （`camera_info_url`、`use_sensor_data_qos`、`serial_number`）。
- 短焦：同样的相机基线 → `config/dual/camera_wide.yaml` → 末尾 dict。
- `serial_number` 在末尾 dict 中由 launch 参数 `tele_serial` / `wide_serial` 绑定，
  默认 `DA6038614` / `DA6038615`。

### 算法

- 长焦 `dart_aim_node`：`params.yaml` → `profiles/<平台>.yaml` →
  `$DART_CONFIG_DIR/params_runtime.yaml` → 覆盖 dict
  `{use_serial: false, detection_topic: /tele/detection}`。
- 短焦 `dart_aim_wide`：把 `params.yaml`/profile 的 `dart_aim_node` 段读成普通 dict →
  `config/dual/aim_wide.yaml` → `$DART_CONFIG_DIR/params_runtime.yaml` → 覆盖 dict
  `{use_serial: false, detection_topic: /wide/detection}`。
- 两个 aim 节点都不再拥有串口；`unified.launch.py` 中由 `dart_fusion_node`
  独占 `/dev/ttyACM0`。

### 融合

- `config/fusion.yaml`（顶层 `dart_fusion_node:`）→
  `$DART_CONFIG_DIR/fusion_runtime.yaml`（存在才叠加）→ 末尾 serial 覆盖 dict。
- 标定工具 `tools/calibrate_dual.py --write` 只更新 `fusion_runtime.yaml` 中的
  `wide_to_tele_scale`、`wide_to_tele_offset_x`、`wide_to_tele_offset_y`、
  `mapping_calibrated`，保留文件里的其它键。

## 快速启动

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

# 融合模式（推荐）
ros2 launch yq_dart_aim unified.launch.py

# 融合 + foxglove
ros2 launch yq_dart_aim unified.launch.py debug:=true

# 无融合直连模式（保留用于对比/回退）
ros2 launch yq_dart_aim dual.launch.py
```

两相机序列号对调：

```bash
ros2 launch yq_dart_aim unified.launch.py \
  tele_serial:=DA6038615 wide_serial:=DA6038614
```

注意：序列号只决定物理相机绑定到哪个逻辑角色；如果镜头和机身整体对调，
还要同步检查短焦 ROI/曝光（`camera_wide.yaml`）与短焦内参
（`camera_info_wide.yaml`）。

## 话题兼容性

- `unified.launch.py` 中短焦 aim 的绝对话题 remap 表与 `dual.launch.py` 完全一致，
  因此 `/wide/dart_debug*`、`/wide/serial`、`/wide/dart_aim/heartbeat` 等旧订阅仍然有效。
- 融合节点的 TX 镜像话题是 **`/fusion/tx`**（`Float32MultiArray`：
  `[send_err, aim_info, enemy, dart_id]`）。`/serial` 继续留给长焦 `dart_aim_node`
  的 MCU 状态镜像，不要用融合节点去抢。
- 融合 RX 调试十六进制仍看 `/serial_debug`，节点状态看 `/fusion/status`。

## 短焦待标定项

- [ ] **短焦内参标定**：`camera_info_wide.yaml` 目前是长焦副本，需用广角镜头重新标定。
- [ ] **短焦 HSV 阈值现场调**：通过 `tune_port=tcp:8767` 调整；广角视场下色块面积、
      光照与长焦不同。
- [ ] **双相机映射标定**：用 `tools/calibrate_dual.py`，步骤见
      [`docs/双相机融合.md`](../../../../docs/双相机融合.md)。

## 服务切换

默认 `rm.service` 仍拉起单相机。切到融合模式需要覆盖看门狗环境变量，
完整命令和故障验收清单见 [`docs/双相机融合.md`](../../../../docs/双相机融合.md)。
