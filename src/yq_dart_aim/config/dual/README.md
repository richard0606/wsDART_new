# 双相机双算法（dual.launch.py）

本目录配合 `launch/dual.launch.py`，把**长焦（模型）+ 短焦（HSV 色块）**两套链路同时拉起。
长焦链路与现有单相机 `start.launch.py` 行为保持一致；短焦链路全部落在 `/wide/` 命名空间下。

## 架构

| 角色 | 节点（FQN） | 可执行文件 | 命名空间 | 序列号参数 | 算法模式 |
| --- | --- | --- | --- | --- | --- |
| 长焦相机 | `/hik_camera` | `hik_camera_node` | 根 | `tele_serial`（默认 `DA6038614`） | — |
| 短焦相机 | `/wide/hik_camera_wide` | `hik_camera_node` | `/wide` | `wide_serial`（默认 `DA6038615`） | — |
| 长焦算法 | `/dart_aim_node` | `dart_aim_node` | 根 | — | `use_model=true`（YOLO/BPU/ORT） |
| 短焦算法 | `/dart_aim_wide` | `dart_aim_node` | 根 | — | `use_model=false`（HSV 色块） |

关键约定：

- 相机节点内部使用**相对话题名**，所以短焦相机放进 `/wide` 命名空间后，话题自动变成
  `/wide/image_raw`、`/wide/image_raw/jpeg`、`/wide/camera_info`，不需要 remap。
- 长焦算法沿用 `params.yaml → profiles/<平台>.yaml → $DART_CONFIG_DIR/params_runtime.yaml`
  三层文件叠加，`usart_port=/dev/ttyACM0`、`tune_port=tcp:8766`、心跳 `/dart_aim/heartbeat` 不变。
- 短焦算法：`params.yaml`/profile 顶层键是 `dart_aim_node:`，对 `dart_aim_wide` 不匹配，
  所以 launch 里用 python 读取后以**普通 dict** 传给节点（launch 会包成 `/**` 生效），
  再叠加 `config/dual/aim_wide.yaml`（`dart_aim_wide:`）与 `params_runtime.yaml` 文件路径。
  短焦差异项见下表。

### 短焦差异项（`aim_wide.yaml`）

| 参数 | 值 | 说明 |
| --- | --- | --- |
| `use_model` | `false` | 走 HSV 色块，不加载模型 |
| `use_serial` | `false` | 不碰下位机串口（MCU 链路归长焦） |
| `tune_port` | `tcp:8767` | 与长焦 `tcp:8766` 错开 |
| `image_topic` | `/wide/image_raw` | 短焦原始图 |
| `image_topic_compressed` | `/wide/image_raw/jpeg` | 短焦 JPEG（实际订阅源） |

其余 HSV 阈值、形态学、目标筛选、偏移等参数沿用 `params.yaml`。
短焦内参见 `camera_info_wide.yaml`（当前为长焦副本，待标定）。
短焦相机曝光/ROI 见 `camera_wide.yaml`（当前抄长焦，待现场标定）。

## 话题对照表

| 话题 | 长焦链路 | 短焦链路 |
| --- | --- | --- |
| 原始图 | `/image_raw` | `/wide/image_raw` |
| JPEG | `/image_raw/jpeg` | `/wide/image_raw/jpeg` |
| 相机内参 | `/camera_info` | `/wide/camera_info` |
| 瞄准结果 | `/dart_debug` | `/wide/dart_debug` |
| 调试图（compressed） | `/dart_debug/image_compressed` | `/wide/dart_debug/image_compressed` |
| 调试图 mask（compressed） | `/dart_debug/mask_compressed` | `/wide/dart_debug/mask_compressed` |
| 模型调试图（compressed） | `/model_debug/image_compressed` | `/wide/model_debug/image_compressed` |
| 串口下发/状态 | `/serial` | `/wide/serial` |
| 串口调试 | `/serial_debug` | `/wide/serial_debug` |
| 心跳 | `/dart_aim/heartbeat` | `/wide/dart_aim/heartbeat` |
| 录制转发（`enable_record=true` 时） | `/debug_record/*` | `/wide/debug_record/*` |

说明：`dart_aim_node.cpp` 内部发布的话题是**绝对名**，短焦实例在 `dual.launch.py` 里
逐条 remap 到 `/wide/` 前缀；订阅端图像话题由 `aim_wide.yaml` 直接指向 `/wide/`。
看门狗默认只检查长焦的 `/dart_aim/heartbeat` 与 `/image_raw/jpeg`，短焦节点是否在线
通过 `MONITORED_NODES` 里的节点名检查。

## 序列号 ↔ 镜头映射

约定（当前假设）：

- `DA6038614` → **长焦** → 根命名空间 `/hik_camera`
- `DA6038615` → **短焦** → `/wide/hik_camera_wide`

两个物理相机对调时，只要在 launch 上交换序列号即可（命名空间/话题结构不变）：

```bash
ros2 launch yq_dart_aim dual.launch.py tele_serial:=DA6038615 wide_serial:=DA6038614
```

注意：序列号只决定“哪个物理相机绑到哪个逻辑角色”。如果实际是**镜头/机身整体对调**，
还要同步把短焦的 ROI/曝光（`camera_wide.yaml`）和短焦内参（`camera_info_wide.yaml`）
改成对应镜头的标定值，否则图像窗口和内参会对不上。

## 手动启动与调试

```bash
# 正常双相机
ros2 launch yq_dart_aim dual.launch.py

# 打开 foxglove_bridge，方便同时看两路画面
ros2 launch yq_dart_aim dual.launch.py debug:=true

# 交换序列号
ros2 launch yq_dart_aim dual.launch.py tele_serial:=DA6038615 wide_serial:=DA6038614
```

调参通道：长焦 `tcp:8766`，短焦 `tcp:8767`（PC 侧 `tools/tune.py` 分别连接）。

## 切换到双相机服务（systemd）

默认 `rm.service` 拉起的是单相机 `yq_dart_aim start.launch.py`。要切到双相机，用 drop-in
覆盖环境变量，不要直接改 `/etc/systemd/system/rm.service`：

```bash
sudo systemctl edit rm.service
```

在打开的编辑器里加入（`Environment=` 多行会累加；`LAUNCH_FILE` 含空格要整体加引号）：

```ini
[Service]
Environment=LAUNCH_FILE="yq_dart_aim dual.launch.py"
Environment=MONITORED_NODES="dart_aim_node dart_aim_wide hik_camera /wide/hik_camera_wide"
Environment=MONITORED_EXES="dart_aim_node dart_aim_node hik_camera_node hik_camera_node"
```

`MONITORED_NODES` 与 `MONITORED_EXES` **按下标一一对应**：两个算法节点都用 `dart_aim_node`
可执行文件，两个相机节点都用 `hik_camera_node` 可执行文件。节点名可写短名
（`hik_camera_wide`）或 FQN（`/wide/hik_camera_wide`），看门狗用 `(^|/)name$` 匹配。

`debug:=true` 也可以塞进 `LAUNCH_FILE`：

```ini
Environment=LAUNCH_FILE="yq_dart_aim dual.launch.py debug:=true"
```

生效：

```bash
sudo systemctl daemon-reload
sudo systemctl restart rm.service
```

回退单相机：

```bash
sudo systemctl revert rm.service   # 删除 drop-in，恢复默认单相机看门狗
sudo systemctl daemon-reload
sudo systemctl restart rm.service
```

看门狗默认值（未设置环境变量时）仍是
`MONITORED_NODES="dart_aim_node hik_camera"`、`MONITORED_EXES="dart_aim_node hik_camera_node"`、
`LAUNCH_FILE="yq_dart_aim start.launch.py"`，单相机行为不变。

## 待办

- [ ] **短焦内参标定**：`camera_info_wide.yaml` 目前是长焦副本，需用广角镜头重新标定，
      并把 `image_width/height` 改到与实际 ROI 一致。
- [ ] **短焦 HSV 阈值现场调**：`params.yaml` 里的 HSV 阈值是给长焦/通用场景的初值，
      短焦广角视场下色块面积/光照不同，需通过 `tune_port=tcp:8767` 现场调。
- [ ] **串口仲裁**：短焦 `use_serial=false`，其瞄准结果（若发布）在 `/wide/serial` 话题，
      MCU 链路归长焦实例独占总线；两路结果的融合/仲裁属于后续工作，暂不在本 launch 内合并。