# 双相机融合架构契约（v1，主代理定死，实现代理不得擅改）

## 总架构

```
hik_camera(614, 长焦) ─ /image_raw/jpeg ─→ dart_aim_node(模型/HSV) ─ /tele/detection ─┐
hik_camera_wide(615, /wide) ─ /wide/image_raw/jpeg ─→ dart_aim_wide(HSV) ─ /wide/detection ─┤
                                                                                          ├→ dart_fusion_node ─→ /dev/ttyACM0
dart_fusion_node ─ /mcu_state（McuState）─→ 两个 aim 节点（use_serial=false 时的 MCU 状态来源）┘
```

- dart_fusion_node 是串口唯一所有者；aim 节点统一 use_serial=false（保留 use_serial=true 的旧单机路径不删）。
- 物理安装：两相机上下紧贴、光心同一铅垂线 → 两 crop 帧坐标近似「缩放+平移」，无旋转。
  映射：x_tele = k * x_wide + bx；y_tele = k * y_wide + by（k=焦距比，bx≈0，by=基线偏移，待标定）。
- 串口协议不变：TX err_of_pix(X误差,已乘p_err) + aim_information(1=瞄准稳定)；RX enemy(0/1/2)+cur(0~3)+encoder_angle。

## 消息定义（A 代理创建，yq_dart_aim/msg/）

DartDetection.msg:
```
std_msgs/Header header        # stamp=图像帧时间
bool valid                    # 本帧是否按 MCU 提示选到了目标
int32 target_type             # 选择时用的 enemy 提示 0/1/2
int32 dart_id                 # cur 0~3
int32 class_id                # 模型类别 id；HSV=-1
float32 confidence            # 模型置信度；HSV=0
float32 center_x              # 目标质心 X（crop 帧像素，未滤波原始值）
float32 center_y              # 质心 Y
float32 err_x                 # 本节点自算 X 误差（含偏移、未乘 p_err），调试用
float32 err_y
bool aimed                    # 本节点瞄准稳定判定
string mode                   # "model" | "hsv"
```

McuState.msg:
```
std_msgs/Header header
int32 enemy
int32 dart_id
float32 encoder_angle
bool fresh                    # 500ms 内收到过校验通过包
```

DartFusionStatus.msg:
```
std_msgs/Header header
string mode                   # DUAL_FUSED / SINGLE_TELE / SINGLE_WIDE / COASTING / NO_DATA
int32 cameras_present         # sysfs 清点 0/1/2
bool tele_fresh
bool wide_fresh
bool mapping_calibrated
float32 fused_x               # 融合目标 X（长焦 crop 帧）
float32 fused_y
float32 send_err              # 实际下发 err_of_pix
float32 aim_information
float32 pos_std               # KF 位置标准差(px)
float32 innovation_tele
float32 innovation_wide
string detail                 # 中文仲裁说明
```

## 话题表（unified.launch.py）

| 话题 | 类型 | 发布者 |
|---|---|---|
| /tele/detection | DartDetection | dart_aim_node（detection_topic 参数 remap） |
| /wide/detection | DartDetection | dart_aim_wide |
| /mcu_state | McuState | fusion（RX 触发 + 10Hz 刷新） |
| /fusion/status | DartFusionStatus | fusion（每处理帧，≤30Hz） |
| /fusion/debug_image | CompressedImage | fusion（订阅 /image_raw/jpeg 解码叠加，≤10fps） |
| /serial | Float32MultiArray [send_err, aim_info, enemy, dart_id] | fusion TX 镜像 |
| /serial_debug | String(RX hex) | fusion |
| /dart_fusion/heartbeat | Header 5Hz | fusion |
| 其余 /dart_debug* /wide/* /image_raw* | 现状不变 | aim/相机 |

## A 代理：fusion 节点（写集：msg/*、include/yq_dart_aim/kalman_filter.hpp、include/yq_dart_aim/fusion_arbiter.hpp、src/kalman_filter.cpp、src/fusion_arbiter.cpp、src/dart_fusion_node.cpp、config/fusion.yaml、test/test_kalman_filter.cpp、test/test_fusion_arbiter.cpp、CMakeLists.txt、package.xml）

1. KalmanFilter（纯类，可单测）：状态 [x, vx]，CV 模型，async 顺序更新：
   - predict(dt)：dt clamp [0, 0.5]s；过程噪声 Q（加速度谱密度 q，默认 50 px/s²）
   - update(z, R)：返回 innovation；chi² 门限 gate_chi2（默认 9.0）超限拒收并计数
   - X 轴用于串口输出；Y 轴独立同构滤波仅调试
   - 宽焦测量先映射到长焦帧：z_t = k*z_w + b，R_t = k²*R_w
2. FusionArbiter（纯类，可单测）：输入两路 {fresh, valid, stamp}，输出模式：
   - 双 fresh+valid → DUAL_FUSED；单路 → SINGLE_TELE/SINGLE_WIDE；
   - 双路皆无 → coast_ms（默认500）内 COASTING（保持上次误差、aim_info=0），超时 NO_DATA（send(0,0)）
   - 切换需 hysteresis_frames（默认3）连续帧确认，防抖
   - fresh 判定：detection_timeout_ms（默认300）内有 valid 帧
   - mapping_calibrated=false 时：DUAL 场景只用长焦更新 KF，宽焦仅作长焦失效时的备份（状态 detail 注明「映射未标定」）
3. dart_fusion_node：
   - 复用 SerialManager/serial_protocol/CoordinateCalculator/constants（AIM_THRESHOLD/AIM_STEADY_MS/AIM_DEAD_ZONE）
   - 串口 RX → enemy/cur/angle + /mcu_state 发布（RX 触发 + 10Hz 定时刷新 fresh 标志）；无串口时 default_target（默认2）兜底，语义同 aim 节点
   - 订阅 /tele/detection /wide/detection → 映射 → KF → 仲裁 → 偏移表 offset_[enemy][cur] + offset_y + p_err → 瞄准稳定判定（与 aim 节点同逻辑：阈值内持续 AIM_STEADY_MS → aim_info=1；死区内 send_err=0）→ SerialManager.send + /serial 镜像 + /fusion/status
   - 相机清点：1Hz 扫 /sys/bus/usb/devices/*/idVendor==2bdf && idProduct==0001 读 serial；tele_serial/wide_serial 参数（默认 DA6038614/DA6038615）；debounce 2s
   - 模式管理：清点=2 → 异步 set_parameters 令 /dart_aim_node use_model=true；清点=1 → 令在场那台的 aim use_model=false（色块优先）；清点=0 → 不动作；切换打日志
   - /fusion/debug_image：订阅 /image_raw/jpeg，≤debug_max_fps 解码，画融合点(绿)/长焦源点(蓝)/宽焦映射点(黄)/十字中心，编码发布
   - 心跳 /dart_fusion/heartbeat 5Hz；参数用 declare_parameter 常规声明（无 automatically_declare_parameters_from_overrides 则无重复声明问题；若开自动声明必须 has_parameter 守卫）
4. config/fusion.yaml（顶层 dart_fusion_node:）：usart_port /dev/ttyACM0、bound_rate 115200、p_err 8.0、offset_y 0.0、offset_0_0..offset_2_3（抄 params.yaml 现值）、detection_timeout_ms 300、coast_ms 500、hysteresis_frames 3、wide_to_tele_scale 1.0、wide_to_tele_offset_x 0.0、wide_to_tele_offset_y 0.0、mapping_calibrated false、kf_q 50.0、kf_r_tele 4.0、kf_r_wide 25.0、gate_chi2 9.0、tele_serial DA6038614、wide_serial DA6038615、default_target 2、debug_max_fps 10、publish_debug_image true
5. CMake：rosidl_generate_interfaces(${PROJECT_NAME} msg/... DEPENDENCIES std_msgs)；fusion 可执行链接 yq_dart_aim_core + rosidl typesupport（参考现有 test 链接方式，用 rosidl_target_interfaces 或 typesupport 目标）；package.xml 加 rosidl_default_generators/runtime + std_msgs；新测试注册进 BUILD_TESTING；保持现有 plain 签名约定（ament_target_dependencies 与 target_link_libraries 不得混用 keyword）
6. 单测：KF predict/update 数值、门限拒收、R 映射 k²；仲裁全状态迁移+滞回+coast 超时；跑 colcon test --packages-select yq_dart_aim 相关用例

## B 代理：aim/相机节点改造（写集：src/yq_dart_aim/src/dart_aim_node.cpp、src/yq_dart_aim/src/param_registry.cpp、src/yq_dart_aim/config/params.yaml、src/ros2_hik_camera/src/hik_camera_node.cpp）

1. dart_aim_node：
   - 新参数 detection_topic（默认 "/detection"）、mcu_state_topic（默认 "/mcu_state"），注册表 system 组 F 标志，params.yaml 同步
   - 每处理帧发布 DartDetection（include "yq_dart_aim/msg/dart_detection.hpp"）：center 用**原始质心**（模型模式用 SG 滤波前的 t.center；HSV 用 selectTarget 结果），valid=选到目标与否，err_x/y=AimResult 原始误差（invalid 时 0），aimed/mode/target_type(aim_hint)/dart_id/confidence/class_id 如实
   - use_serial=false 时订阅 mcu_state_topic（McuState）：更新 current_target_/current_dart_id_/rx_angle 与「500ms 有效窗」（语义对齐 SerialManager.hasValidData），fresh=false 或超时走现有兜底（model_default_target）；use_serial=true 旧路径完全不动
   - 不改变现有调试图/调参/SAVE/心跳行为
2. hik_camera_node：serial_number 非空但枚举不到 → 不再 FATAL 退出，改为节流 ERROR + 1s 重枚举循环（节点存活，热插拔自愈），与现有「无相机」循环同构；仅 !rclcpp::ok() 时退出
3. 编译依赖 A 的 msg 头文件，A 未完成时本地编译可能失败——如实报告，不要自己造 msg 文件

## C 代理：launch/工具/文档（写集：src/yq_dart_aim/launch/unified.launch.py、tools/calibrate_dual.py、src/yq_dart_aim/config/dual/README.md、docs/双相机融合.md）

1. unified.launch.py：两相机（serial_number 绑定，参数分层同 dual.launch.py）+ 两 aim（use_serial=false 覆盖、detection_topic 分别 /tele/detection /wide/detection，其余分层同 dual）+ dart_fusion_node（config/fusion.yaml）+ foxglove（debug 参数，默认 false）；launch 参数 tele_serial/wide_serial/debug；短焦 aim 绝对话题 remap 表照抄 dual.launch.py
2. tools/calibrate_dual.py：订阅 /tele/detection /wide/detection，静态目标下收集配对 valid 样本（时间对齐 ≤50ms），最小二乘解 k/bx/by，打印结果与 ros2 param set 命令；--write 可选写 $DART_CONFIG_DIR/fusion_runtime.yaml（若实现则 unified.launch 需叠加该文件，与 A 的 fusion 参数声明兼容）
3. 文档：架构图、话题表、模式机、标定步骤（利用铅垂线约束）、服务切换（systemctl edit rm.service：LAUNCH_FILE="yq_dart_aim unified.launch.py debug:=true"、MONITORED_NODES="dart_aim_node dart_aim_wide hik_camera /wide/hik_camera_wide dart_fusion_node"、MONITORED_EXES="dart_aim_node dart_aim_node hik_camera_node hik_camera_node dart_fusion_node"）、故障注入验收步骤（遮镜头/拔 USB 看模式迁移）
4. 看门狗不改代码（env 覆盖已支持）；验证 python py_compile + launch mock

## 验收（主代理在 NUC 执行）

- 双相机：DUAL_FUSED（标定后）/ 长焦主用（未标定），两路 30fps
- 遮宽焦 → SINGLE_TELE；遮长焦 → SINGLE_WIDE；恢复 → 回 DUAL，滞回无抖动
- 拔一台 USB → cameras_present=1，在场 aim 切 HSV；插回 → 恢复双相机角色
- /fusion/status、/serial、debug 话题齐全；看门狗无误重启