# ros2_hik_camera

海康（Hikrobot）USB3.0 工业相机的 ROS 2 Humble 驱动（rclcpp 组件），供 `yq_dart_aim` 飞镖视觉使用。

## Usage

```bash
ros2 launch hik_camera hik_camera.launch.py
# 通常由 yq_dart_aim 的 start.launch.py 一并拉起（sensor data QoS）
```

## 发布的话题

| 话题 | 类型 | 说明 |
|---|---|---|
| `/image_raw` | `sensor_msgs/Image`（bgr8） | 只在**有订阅者**时才转换+发布；标定尺寸匹配时同时发 `/image_raw/camera_info` |
| `/image_raw/jpeg` | `sensor_msgs/CompressedImage` | 直出 JPEG（约 100KB/帧），只在有订阅者时编码；也是看门狗的相机心跳 |

## Params（`config/camera_params.yaml`）

运行期可改（`ros2 param set /hik_camera ...`，或由 dart_aim 的调参通道转发）：

| 参数 | 类型 | 说明 |
|---|---|---|
| `exposure_time` | int | 曝光时间（us）。10ms → 相机最高约 100fps；节点会先关掉自动曝光 |
| `gain` | int/double | 增益；节点会先关掉自动增益 |

只在启动时生效（运行期 `set` 会被拒绝并提示重启）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `acquisition_fps` | 30.0 | 相机侧采集帧率上限（`AcquisitionFrameRate`），0 = 不限 |
| `publish_fps` | 0 | 节点侧发布限速，0 = 不限；开启后按 0.9× 周期容忍避免拍频丢帧 |
| `jpeg_quality` | 80 | `/image_raw/jpeg` 的 JPEG 质量 |
| `image_width` / `image_height` | 0 / 0 | 0 = 相机最大分辨率 |
| `roi_width` / `roi_height` / `roi_offset_x` / `roi_offset_y` | 1280 / 720 / -1 / 76 | 相机硬件 ROI（裁剪下放）。`roi_offset_y` 固定 76，别改回 -1（见根目录 readme） |
| `pixel_format` | BGR8 | 相机 ISP 直出格式；不支持时自动回退 OpenCV 去马赛克并如实标 `bgr8` |
| `demosaic_backend` | opencv | `opencv`（快）/ `sdk`（对照用） |
| `demosaic_threads` | 1 | OpenCV 去马赛克线程数（板端别开多，CPU 留给推理） |
| `use_sensor_data_qos` | false | 话题 QoS（start.launch.py 里会传 true） |
| `camera_info_url` | package://hik_camera/config/camera_info.yaml | 标定文件；**尺寸必须与实际输出一致**（1280x720），否则只发图不发 camera_info |
| `image_raw.enable_pub_plugins` | [image_transport/raw] | 关掉 image_transport 的 compressed/theora 插件 |

运行时覆盖层：`$DART_CONFIG_DIR/camera_params_runtime.yaml`（dart_aim 调参 SAVE 写出）会在
`camera_params.yaml` 之后叠加，存在才生效。

## 编译

```bash
colcon build --packages-select hik_camera        # 默认 Release；hikSDK 按目标架构自动选 amd64/arm64
```
