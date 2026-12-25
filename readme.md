# RM 飞镖镖架视觉识别系统

## 快速启动

```bash
source /opt/ros/humble/setup.bash
source /path/to/wsDART_new/install/setup.bash      # RDK X5 上是 /root/dart_ws_on
ros2 launch yq_dart_aim start.launch.py
```

`debug`（foxglove_bridge）**默认关闭**：板端比赛时不把全部话题镜像出去吃带宽。需要看图时：

```bash
ros2 launch yq_dart_aim start.launch.py debug:=true
```

## 配置分层（每台机器一套，改默认值与改现场值分开）

```
<包 share>/config/params.yaml              打包默认值（改它 = 改代码里的默认，随 colcon build 更新）
  └ config/profiles/{board,x86}.yaml        平台差异项：aarch64 选 board，其它选 x86（launch 自动选）
      └ $DART_CONFIG_DIR/params_runtime.yaml   调参 SAVE 的产物，launch 自动叠加（存在才叠加）
```

- `DART_CONFIG_DIR` 由 `register_service.sh` 设成 `<工作区>/config_runtime/`（已 .gitignore）；
  手动 `ros2 launch` 想叠加运行时文件就先 `export DART_CONFIG_DIR=<工作区>/config_runtime`。
- 相机参数同理：`camera_params.yaml` → `$DART_CONFIG_DIR/camera_params_runtime.yaml`。
- 回到默认：删掉 `params_runtime.yaml`（和 `camera_params_runtime.yaml`）重启即可。
- launch 参数 `crop_width` / `crop_height` / `infer_backend` **不传就不覆盖** yaml（以前默认值会无条件覆盖）。
- 启动日志会逐项打印生效参数，并对 yaml 里拼错的键名、把 double 写成整数字面量（`130` 而非 `130.0`）的参数告警。
- `hik_camera_node` 启动时校验 `camera_info.yaml` 的尺寸与实际输出一致，不一致只发图不发 camera_info 并打 ERROR。

## 心跳与看门狗

- `dart_aim_node` 由**执行器线程**每 200ms 发一帧 `std_msgs/Header` 到 `/dart_aim/heartbeat`：
  进程活着但执行器卡死（例如以前相机参数同步 `wait_for` 阻塞）时心跳会停。
- `rm_watch_dog.sh`（`rm.service`）判活三件事，任一失败重启整栈：
  1. `timeout 5 ros2 node list --no-daemon`（不依赖 ros2 daemon），失败再用 `pgrep -x` 兜底；
  2. `timeout 3 ros2 topic echo --once --no-daemon /dart_aim/heartbeat`；
  3. 同样方式检查 `/image_raw/jpeg`（相机出流）。
- 停止用 `setsid` + 整组 `SIGINT`，最多等 8s 再 `SIGKILL`，**确认退出后才重新拉起**（避免旧相机节点还握着设备）。
- 验证：`kill -STOP $(pgrep -x dart_aim_node)` 冻结进程 → 5s 内看门狗日志出现 `heartbeat lost`。

## 调参（不用浏览器）

PC 上跑 `python3 tools/tune.py`，出中文菜单，非技术人员也能用。硬件有三种接法，任选一种：

| 通道 | 需要什么 | `params.yaml` 里设 |
|------|---------|-------------------|
| **USB 网络**（推荐） | 一根 Type-C **数据线** | `tune_port: tcp:8766` |
| USB-TTL 串口 | USB-TTL + 三根线 | `tune_port: /dev/ttyACM1` |
| 板载串口 | USB-TTL 接排针 UART | `tune_port: /dev/ttyS1` |

走网络通道时连板子的 **Type-C/OTG 口**（不是接相机的 USB-A 口），PC 上把新网卡的地址
填成 `192.168.128.1 / 255.255.255.0`（网关留空），然后：

```bash
python3 tools/tune.py                     # 自动挑通道：先网络，再串口
python3 tools/tune.py --net 192.168.128.10  # 明确走网络
python3 tools/tune.py --port COM5           # 明确走串口（需 pyserial）
```

**PC 上只需要 `tools/tune.py` 这一个文件**，走网络通道零依赖（Python 3.8+ 自带 `socket` 即可，
不用 `pip install` 任何东西）。只有改用串口通道才需要 `pip install pyserial`。

调参通道和下位机 MCU 的 `/dev/ttyACM0` 是分开的；万一两个参数填成同一设备，程序会拒绝
启动调参，绝不会污染 MCU 视觉协议。

改完记得选「5) 保存到板子」，否则重启丢失。完整说明见 `docs/串口调参指南.md`。

## 编译

```bash
cd /path/to/wsDART_new      # RDK X5 上是 /root/dart_ws_on，NUC 上是 ~/DART_WS
source /opt/ros/humble/setup.bash
colcon build                # 两个包默认 Release（-O3）；要调试符号用 --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
colcon test --packages-select yq_dart_aim   # 不需要硬件的单测（串口协议/SG 滤波/模型解码/yaml/注册表/目标筛选）
colcon test-result --all
```

**X5 板端纯 HSV 色块构建（不用模型识别）**：`config/profiles/board.yaml` 把
`use_model` 覆盖为 `false`（x86 仍保留 `params.yaml` 的模型默认）。板端只跑传统 HSV
色块时用：

```bash
bash tools/build_x5_hsv.sh   # 四个模型后端全关：不链接 libdnn/onnxruntime/openvino/opencv_dnn
```

等价于 `colcon build --packages-select yq_dart_aim --cmake-args -DDART_ENABLE_BPU=OFF
-DDART_ENABLE_ORT=OFF -DDART_ENABLE_OPENVINO=OFF -DDART_ENABLE_DNN=OFF`。
改回模型识别时用普通 `colcon build` 重编，并把 `board.yaml` 的 `use_model` 去掉/设 true。

## 图像处理放在哪：相机侧 vs 主机侧

先说结论：**这台相机（MV-CU013-A0UC）的 ISP 做不了去马赛克/上色**，但裁剪可以下放，
另外调试图像曾经是 CPU 上的最大浪费。三条实测结论：

| 处理 | 在哪做 | 说明 |
|------|--------|------|
| 裁剪（ROI） | **相机** | `roi_height: 720`，相机只传下游要用的行 |
| 去马赛克 Bayer→BGR | 主机 | 相机不支持 BGR8 直出，只能在主机做（已用 OpenCV 替代更慢的 SDK 转换） |
| 图像传输 | **相机直发 JPEG** | 1280×720 bgr8 每帧 2.76MB，在 Fast DDS 上实测只能送出 2~6fps；改用 `/image_raw/jpeg`（约 100KB/帧），全链路稳定 30Hz |
| JPEG 调试图 | 主机独立线程 | 限速 `debug_max_fps`（板端 10，x86 60，见 `config/profiles/`），编码前缩到 640 宽 |

**为什么相机 ISP 不可用**（实测，不是猜测）：

- `MV_CC_GetPixelFormat` 的支持列表里只有 5 个 Bayer/Mono 格式，**没有 BGR8/RGB8**。
- GenICam XML 里 BGR8 的可用条件是 `Is_Just_Bayer8_Ava = (INQ && ADCBitDepth==0) ? 0 : 1`，
  即只要 ADC 位深不是 0 就该解锁。
- 但 `ADCBitDepth` 寄存器是**只读**的：`MV_CC_SetEnumValue` 返回 `MV_E_GC_ACCESS`，
  直接写寄存器 `0x30720` 返回 `MV_E_NO_PERMISSION`。所以解锁不了。
- 传感器确实是彩色的（实测 Bayer 2×2 单元极差 6.1，明显高于噪声 3.0），不是单色机型。

**ROI 下放的实测收益**（`camera_params.yaml` 里 `roi_height: 720`）：

| 指标 | 相机吐全幅 1280×1024 | 相机 ROI 1280×720 |
|------|---------------------|-------------------|
| 相机节点 CPU | 25.0% 单核 | **19.0% 单核** |
| 单帧去马赛克 | 4.47 ms | **3.06 ms** |
| USB 传输量 | 1.31 MB/帧 | **0.92 MB/帧** |

**ROI 固定窗口**（`camera_params.yaml` 里 `roi_height: 720` 且 `roi_offset_y: 76`）：
相机只输出下游实际要用的行。**`roi_offset_y` 不要改回 -1**——相机节点读 Height 上限在
复位 Offset 之前，上限值取决于相机上次断电前的状态，用 -1 会让窗口每次重启在
@76 / @152 / 回退全幅之间跳变；76 = 标定时代原软裁剪的等价窗口（sensor 行 76..796），
实测与原来的「主机软裁剪」**逐像素一致**，所以**标定好的偏移表和模型输入都不用重做**。
改 `crop_height` 时记得同步改 `roi_height`。

> ⚠️ 调 `crop_height` 而忘了改 `roi_height`，相机会传下位用不到的行（白费 USB）或反过来裁少了。

**改 Bayer 码前先跑验证**：OpenCV 与 GenICam 的 Bayer 命名规则**不一致**，
名字相同不代表排列相同，按名字硬对应会让红蓝颠倒（HSV 阈值直接失效）。
本项目实测出来的对应表见 `hik_camera_node.cpp` 的 `opencvConvFor()`，
验证工具：

```bash
bash src/ros2_hik_camera/tools/probe_bayer_map.sh
```

### 模型推理后端（运行期切换）

> X5 板端单相机（12mm）当前**不走模型**：`config/profiles/board.yaml` 已把 `use_model`
> 设为 `false`，走传统 HSV 色块方案；纯 HSV 构建见上面「编译」一节，运行时不需要
> BPU/ONNX Runtime 等推理库，也不加载 `.bin`/`.onnx`。

模型识别有两条路径，由 `params.yaml` 的 `infer_backend` 在**运行期**切换，不用重新编译：

| 取值 | 说明 | 模型文件 |
|---|---|---|
| `auto` | 按平台自动：BPU → OpenVINO → ORT → DNN（推荐，跨平台共用一套配置） | 依后端 |
| `BPU` | RDK X5 BPU（hobot_dnn），板子部署用，速度最快 | `model_path_bpu` 指向量化 `.bin` |
| `OPENVINO` / `ov` | OpenVINO（Intel CPU/iGPU），x86/NUC 部署用 | 同 CPU |
| `CPU` | ONNX Runtime，纯 CPU 推理，用于没量化模型时验证 | `model_path_cpu` 指向切好后的 `.onnx` |
| `DNN` | OpenCV DNN，备选（比 ONNX Runtime 慢） | 同 CPU |

```yaml
use_model: true          # 一级开关：模型模式（false = 传统 HSV）
infer_backend: auto      # 二级开关：auto / BPU / OPENVINO / CPU / DNN
model_path_cpu: praysky_coord_576x768_cut.onnx    # 相对路径按包 share/model 解析
model_path_bpu: praysky_coord_576x768.bin
model_nms_threshold: 0.7 # 同类框 IoU NMS（0.7 = 与模型内置 NMS 一致）
```

运行时切换（会自动卸载旧后端、热加载新模型，失败明确报错并退回 HSV）：

```bash
ros2 param set /dart_aim_node infer_backend BPU
```

编译期只决定"哪些后端编进程序"（默认自动探测依赖）：

```bash
# 板子上 ONNX Runtime 已装在 /usr/local（v1.19.2），裸 colcon build 就能自动探测到；
# 换一台没装的机器时再指定路径：
colcon build --cmake-args -DORT_ROOT=/path/to/onnxruntime-linux-aarch64

# 关掉某个后端（减小体积/避免缺依赖）
colcon build --cmake-args -DDART_ENABLE_ORT=OFF -DDART_ENABLE_OPENVINO=OFF

# params.yaml 没写 infer_backend 时（或写 auto）的首选后端；AUTO=按平台自动
colcon build --cmake-args -DDART_INFER_BACKEND=BPU
```

编译日志会打印实际启用的后端，例如：

```
yq_dart_aim: BPU 后端 = 启用 (/usr/lib/libdnn.so)
yq_dart_aim: CPU(ORT) 后端 = 启用 (/usr/local/lib/libonnxruntime.so)
```

> BPU 需要量化好的 `.bin`（生成流程见 `docs/BPU部署指南.md`）；CPU 需要切掉后处理的 `.onnx`（同文档第 2 步）。
> CPU 路径在 RDK X5 上单帧约 0.5 秒，只能用来验证流程，不能实时运行。
> **BPU 路径 2026-10-16 已上板实跑**：单帧约 22ms（含 BGR→NV12 转换），模型为 CoordAtt 版
> `praysky_coord_576x768.bin`；模型模式预处理同步改为 letterbox（与训练/标定分布一致）。
> 完整的量化部署经验（选型、验证方法、踩坑、实测数据）见 `docs/量化部署经验总结.md`。

## x86 / NUC 适配（2026-11）

同一套代码在 NUC（i7-1260P，Ubuntu 22.04 + ROS humble）上的实测结论：

**推理后端**
- 新增 OpenVINO 后端（CMake 自动探测 `OpenVINOConfig.cmake`，`DART_ENABLE_OPENVINO=AUTO|ON|OFF`）；
- CPU 4 线程 **16.7 ms/帧**；Iris Xe GPU 单帧 10.1 ms，但**端到端反而更慢**
  （主回调 12 Hz vs 27 Hz）——每次推理要在内存和 iGPU 之间拷 5.3 MB 输入 + 1 MB 输出，
  共享内存带宽与 DDS 抢资源。所以默认 CPU，需要时用 `DART_OV_DEVICE=GPU` 切换；
- Intel GPU 需要系统装 `intel-opencl-icd`，否则 OpenVINO 只识别到 CPU；
- 线程数用 `DART_OV_THREADS` 覆盖，默认 4（正好吃满 4 个 P 核；6/8 线程会被调度到 E 核，反而更慢）。

**图像链路（关键）**
- 1280×720 bgr8 每帧 2.76 MB，经 Fast DDS 实测只能送出 **2~6 fps**（与 QoS、CycloneDDS 无关）；
- 改为相机节点直接发布 `/image_raw/jpeg`（约 100 KB/帧），dart_aim 端解码，
  DDS 带宽 **105 MB/s → 2.9 MB/s**，主回调/调试图全部稳定 **30 Hz**；
- 相机侧 `acquisition_fps: 30` 限采集帧率；节点侧 `publish_fps: 0`（不限，需要再压才开），
  raw/JPEG 都只在有订阅者时才序列化发布；
- 关闭自动曝光/自动增益：暗光下曝光被自动拉长会把帧率拖到约 12 fps。

## 生产部署（systemd 开机自启）

```bash
cd /path/to/wsDART_new/src/rm_start
sudo WORKSPACE_DIR=/path/to/wsDART_new ./register_service.sh
```

- 服务名 `rm.service`，看门狗每 5 秒按「节点在线 + `/dart_aim/heartbeat` + `/image_raw/jpeg`」判活，
  掉线/卡死自动重启整栈（见上面「心跳与看门狗」）；
- 运行日志在 `<工作区>/screen.output`，看门狗日志 `/tmp/rm_watchdog.log`；
- 运行时配置目录 `<工作区>/config_runtime/`（`DART_CONFIG_DIR`，调参 SAVE 写这里）；
- USB 网络调参服务（`dart-usb-network.service`）只在 aarch64 板端安装，x86 上自动跳过。

## 调试命令

### 节点与话题

```bash
# 查看运行中的节点
ros2 node list

# 查看所有话题
ros2 topic list

# 查看话题信息（类型、发布者、订阅者）
ros2 topic info /dart_debug
ros2 topic info /image_raw

# 查看话题频率
ros2 topic hz /image_raw
ros2 topic hz /dart_debug

# 查看话题带宽
ros2 topic bw /image_raw
```

### 实时数据查看

```bash
# 查看瞄准误差（x=水平误差, y=垂直误差, z=0）
ros2 topic echo /dart_debug

# 查看串口接收数据（target, dart_id, encoder_angle）
ros2 topic echo /serial

# 查看串口原始 hex 数据
ros2 topic echo /serial_debug

# 查看调试图像（会刷屏，建议用 foxglove）
ros2 topic echo /dart_debug/image --no-arr
```

### 串口调试

```bash
# 查看串口设备
ls -la /dev/ttyACM*

# 查看串口权限
ls -la /dev/ttyACM0

# 临时赋予串口权限
sudo chmod 666 /dev/ttyACM0

# 监听串口原始数据（需安装 screen）
screen /dev/ttyACM0 115200

# 查看串口 hex 调试输出
ros2 topic echo /serial_debug
```

### 图像调试

```bash
# 保存一帧调试图像到文件
ros2 topic echo /dart_debug/image --no-arr | head -20
```

### Foxglove 远程可视化

```bash
# foxglove_bridge 默认监听 8765 端口
# 在 Foxglove Studio 中连接 ws://<机器IP>:8765
# 可查看：实时图像、调试图像、mask、串口数据、瞄准误差
```

### systemd 服务管理

```bash
# 查看服务状态
systemctl status rm.service

# 启动/停止/重启服务
sudo systemctl start rm.service
sudo systemctl stop rm.service
sudo systemctl restart rm.service

# 查看服务日志
journalctl -u rm.service -f          # 实时跟踪
journalctl -u rm.service --since today  # 今天的日志
journalctl -u rm.service -n 100      # 最近 100 行

# 禁用/启用开机自启
sudo systemctl disable rm.service
sudo systemctl enable rm.service

# 手动清理所有 ROS 进程
sudo bash /usr/sbin/rm_clean_up.sh

# 查看 watchdog 日志
cat /tmp/rm_watchdog.log
tail -f /tmp/rm_watchdog.log
```

### ROS2 通用调试

```bash
# 查看 ROS2 daemon 状态
ros2 daemon status

# 重启 ROS2 daemon
ros2 daemon stop && ros2 daemon start

# 查看节点的连接关系
ros2 node info /dart_aim_node

# 查看 ROS2 日志目录
ls /root/.ros/log/

# 查看 launch 输出
cat /path/to/wsDART_new/screen.output      # 工作区根目录下
```

### 常见问题排查

```bash
# 相机未找到
# 检查 USB 连接
lsusb | grep -i hikvision
# 检查相机节点日志
journalctl -u rm.service | grep -i camera

# 串口连接失败
# 检查设备是否存在
ls /dev/ttyACM*
# 检查权限
ls -la /dev/ttyACM0
# 检查串口是否被占用
sudo fuser /dev/ttyACM0

# 编译失败
# 清除旧产物重新编译
rm -rf build/ install/ log/
source /opt/ros/humble/setup.bash
colcon build
```

### 局域网代理

```bash
export HTTP_PROXY=http://10.35.11.222:7897
export HTTPS_PROXY=http://10.35.11.222:7897
export ALL_PROXY=socks5://10.35.11.222:7897
# 内网地址不走代理，避免ssh、局域网访问卡住
export NO_PROXY=localhost,127.0.0.1,192.168.*,10.*
```

```bash
# 查看出口IP，验证代理是否生效
curl https://api.ipify.org
# 访问github测试
curl -I https://github.com
```

