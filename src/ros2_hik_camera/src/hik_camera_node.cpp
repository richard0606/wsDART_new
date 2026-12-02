// hik_camera_node：海康（Hikrobot）MV 相机驱动节点
//
// 功能：枚举/打开相机 → 配置 ROI、像素格式、曝光、增益、帧率 → 取流 →
//       发布 /image_raw（image_transport，含 camera_info）与 /image_raw/jpeg（直出 JPEG）。
//
// 关键设计（踩过的坑都在注释里）：
//   1. Bayer->BGR 转换优先交给相机 ISP（SetPixelFormat + 回读确认），其次 OpenCV（SIMD，快 5 倍），
//      最后才是 SDK 的 ConvertPixelType。
//   2. 只发有人订阅的流：raw 2.76MB/帧，Foxglove 不连时不序列化（V-11）。
//   3. CameraInfo 尺寸与实际图像不一致时不发 camera_info（V-26），避免下游拿错内参。
//   4. 采集线程由 stop_ 原子量控制退出，析构先置位再 join（V-25），组件容器卸载不卡。
#include "MvCameraControl.h"

// ROS
#include <camera_info_manager/camera_info_manager.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/utilities.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
// OpenCV 放在 ROS 头之后：OpenCV 会带进 console_bridge/console.h，
// 放在前面会和 rclcpp 的头互相干扰（报 "expected unqualified-id before 'namespace'"）
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <vector>

namespace hik_camera {

// 像素格式值翻译成人能读的名字。
// 判断"转换到底在不在相机上做"的关键：看到 Bayer* 就说明相机吐的是
// 原始马赛克数据，去马赛克和上色是在 X5 的 CPU 上由 SDK 完成的。
static const char* pixelFormatName(enum MvGvspPixelType t) {
    switch (t) {
        case PixelType_Gvsp_BayerGB8:    return "BayerGB8(原始马赛克)";
        case PixelType_Gvsp_BayerRG8:    return "BayerRG8(原始马赛克)";
        case PixelType_Gvsp_BayerBG8:    return "BayerBG8(原始马赛克)";
        case PixelType_Gvsp_BayerGR8:    return "BayerGR8(原始马赛克)";
        case PixelType_Gvsp_BayerGB10:   return "BayerGB10(原始马赛克)";
        case PixelType_Gvsp_BayerRG10:   return "BayerRG10(原始马赛克)";
        case PixelType_Gvsp_BayerBG10:   return "BayerBG10(原始马赛克)";
        case PixelType_Gvsp_BayerGR10:   return "BayerGR10(原始马赛克)";
        case PixelType_Gvsp_Mono8:       return "Mono8(灰度)";
        case PixelType_Gvsp_Mono16:      return "Mono16(灰度)";
        case PixelType_Gvsp_BGR8_Packed: return "BGR8(相机ISP已上色)";
        case PixelType_Gvsp_RGB8_Packed: return "RGB8(相机ISP已上色)";
        default:                         return "其它格式";
    }
}

// 把相机的像素格式映射到 OpenCV 的去马赛克/转换码。
// 返回 -1 表示这个格式 OpenCV 处理不了（走 SDK 回退路径）。
//
// 【实测结论】OpenCV 与 GenICam 的 Bayer 命名规则不一致，名字相同并不代表
// 排列相同，按名字硬对应会把 R/B 通道整体互换（红蓝颠倒，肉眼可见，且会
// 让 HSV 阈值全部失效）。下表不是按名字推的，是用 SDK 自己的
// MV_CC_ConvertPixelType 当基准实测出来的：
//
//   做法：合成一张 2x2 四格各填不同数值的"探针图"，同一张图分别喂给
//         SDK 与各 OpenCV 码，读取 2x2 四格各自被判成 B/G/R 中的哪个，
//         排列完全相同的即为正确映射（不受光照与图像内容影响）。
//   结果（SDK 像素类型 -> OpenCV 码）：
//         BayerGB8 -> COLOR_BayerGR2BGR   (原代码误写成 GB2BGR，红蓝反了)
//         BayerGR8 -> COLOR_BayerGB2BGR
//         BayerBG8 -> COLOR_BayerRG2BGR
//         BayerRG8 -> COLOR_BayerBG2BGR
//   规律：OpenCV 的名字正好是 SDK 名字里 G 与 B 对调，改这张表前
//         务必用 tools/probe_bayer_map 重测一遍。
static int opencvConvFor(enum MvGvspPixelType t) {
    switch (t) {
        case PixelType_Gvsp_BayerGB8: return cv::COLOR_BayerGR2BGR;
        case PixelType_Gvsp_BayerGR8: return cv::COLOR_BayerGB2BGR;
        case PixelType_Gvsp_BayerBG8: return cv::COLOR_BayerRG2BGR;
        case PixelType_Gvsp_BayerRG8: return cv::COLOR_BayerBG2BGR;
        case PixelType_Gvsp_Mono8:    return cv::COLOR_GRAY2BGR;
        default:                      return -1;
    }
}

// SDK 里的序列号/型号是定长 unsigned char 数组，不保证一定带结尾 '\0'。
// 按数组容量截断后再转 std::string，避免匹配和日志时越界读。
template <std::size_t N>
static std::string fixedCharArrayToString(const unsigned char (&buf)[N]) {
    std::size_t len = 0;
    while (len < N && buf[len] != '\0') {
        ++len;
    }
    return std::string(reinterpret_cast<const char*>(buf), len);
}

// 本仓库的 SDK 只有 stUsb3VInfo（USB2/USB3 相机共用这个结构），没有 stUsb2VInfo。
// 其它传输层的序列号也一并提取，匹配失败时能完整打印实际枚举结果。
static std::string deviceSerialNumber(const MV_CC_DEVICE_INFO* dev) {
    if (dev == nullptr) return {};
    if (dev->nTLayerType == MV_USB_DEVICE) {
        return fixedCharArrayToString(dev->SpecialInfo.stUsb3VInfo.chSerialNumber);
    }
    if (dev->nTLayerType == MV_GIGE_DEVICE) {
        return fixedCharArrayToString(dev->SpecialInfo.stGigEInfo.chSerialNumber);
    }
    if (dev->nTLayerType == MV_CAMERALINK_DEVICE) {
        return fixedCharArrayToString(dev->SpecialInfo.stCamLInfo.chSerialNumber);
    }
    return {};
}

static std::string deviceModelName(const MV_CC_DEVICE_INFO* dev) {
    if (dev == nullptr) return {};
    if (dev->nTLayerType == MV_USB_DEVICE) {
        return fixedCharArrayToString(dev->SpecialInfo.stUsb3VInfo.chModelName);
    }
    if (dev->nTLayerType == MV_GIGE_DEVICE) {
        return fixedCharArrayToString(dev->SpecialInfo.stGigEInfo.chModelName);
    }
    if (dev->nTLayerType == MV_CAMERALINK_DEVICE) {
        return fixedCharArrayToString(dev->SpecialInfo.stCamLInfo.chModelName);
    }
    return {};
}

class HikCameraNode : public rclcpp::Node {
public:
    // 自动把 yaml 里出现的键声明成参数：camera_params.yaml 里的 image_raw.enable_pub_plugins
    // 是 image_transport 用 get_parameter_or 读的，不声明就会被静默忽略（V-38 同类问题）。
    explicit HikCameraNode(const rclcpp::NodeOptions& options)
        : Node("hik_camera",
               rclcpp::NodeOptions(options).automatically_declare_parameters_from_overrides(true)) {
        RCLCPP_INFO(this->get_logger(), "Starting HikCameraNode!");

        // 选相机参数必须在 openCamera() 之前读取：非空时按序列号绑定，
        // 空字符串保持旧行为（打开枚举到的第一台）。
        serial_number_ =
            declareOrGet("serial_number", rclcpp::ParameterValue(std::string(""))).get<std::string>();

        if (!openCamera()) {
            // 失败原因已经在 openCamera() 里打过了；这里只负责干净退出：
            // 释放句柄、关掉 rclcpp，让 spin() 立刻返回，进程结束（由 systemd 拉起）
            releaseCamera();
            rclcpp::shutdown();
            return;
        }

        // ---- 运行期可改 / 只读 参数 ----
        use_sensor_data_qos_ =
            declareOrGet("use_sensor_data_qos", rclcpp::ParameterValue(true)).get<bool>();

        {
            rcl_interfaces::msg::ParameterDescriptor d;
            d.description = "Bayer->BGR 转换后端: opencv(快,默认) / sdk(与旧行为一致,用于对照)";
            const std::string backend =
                declareOrGet("demosaic_backend", rclcpp::ParameterValue(std::string("opencv")), d)
                    .get<std::string>();
            use_opencv_demosaic_ = (backend != "sdk");

            // OpenCV 的线程池是自旋等待的：整机上 dart_aim_node 已经吃掉 4~5 核，
            // 这里再开 8 个线程只会互相空转，把 %CPU 抬高而墙钟时间并不变好。
            // 所以限制成 1 线程：转换本来就只要几毫秒，省下的核留给推理。
            d.description = "OpenCV 去马赛克使用的线程数（0=用 OpenCV 默认）";
            const int ocv_threads = static_cast<int>(
                declareOrGet("demosaic_threads", rclcpp::ParameterValue(1), d).get<int64_t>());
            if (ocv_threads > 0) cv::setNumThreads(ocv_threads);
            RCLCPP_INFO(this->get_logger(), "Bayer->BGR 转换后端: %s, OpenCV 线程数: %d",
                        use_opencv_demosaic_ ? "opencv" : "sdk", cv::getNumThreads());

            d.description = "节点侧发布限速(fps)，0=不限（相机侧 acquisition_fps 已经限过一次）。"
                            "只给调试/弱网用；开启后用 0.9x 周期容忍，避免与相机周期拍频丢帧";
            publish_fps_ = static_cast<int>(
                declareOrGet("publish_fps", rclcpp::ParameterValue(0), d).get<int64_t>());
            d.description = "相机采集帧率上限(fps)，0=不限制（相机能跑到 67~134fps，全发只会压垮 DDS）";
            acquisition_fps_ =
                declareOrGet("acquisition_fps", rclcpp::ParameterValue(30.0), d).get<double>();
            d.description = "/image_raw/jpeg 的 JPEG 质量(1~100)，80 与 dart_aim 调试图一致，编码时间比 90 省约 1/3";
            const int64_t jpeg_quality =
                declareOrGet("jpeg_quality", rclcpp::ParameterValue(80), d).get<int64_t>();
            jpeg_quality_ = static_cast<int>(std::clamp<int64_t>(jpeg_quality, 1, 100));
        }

        // 显式设置分辨率与像素格式（必须在 StartGrabbing 之前）
        configureImageFormat();
        declareCameraParameters();

        // ---- 触发模式必须在 StartGrabbing 之前关掉（V-24）----
        // 放在采集线程里设：StartGrabbing 已经开始，相机若处于外触发模式就一直等触发，
        // GetImageBuffer 超时 -> 误判成相机故障。
        if (MV_OK != MV_CC_SetTriggerMode(camera_handle_, MV_TRIGGER_MODE_OFF)) {
            RCLCPP_WARN(this->get_logger(), "Failed to set trigger mode off");
        }

        // 限制相机出图帧率：1280x720 BGR 每帧 2.76MB，默认 67fps 就是 185MB/s 的
        // DDS 流量，而检测链路只处理得动 ~30fps，多余帧只会增加延迟和带宽争抢。
        if (acquisition_fps_ > 0.0) {
            if (MV_OK != MV_CC_SetBoolValue(camera_handle_, "AcquisitionFrameRateEnable", true)) {
                RCLCPP_WARN(this->get_logger(),
                            "Failed to enable frame rate control (相机不支持则退回节点侧降频)");
            }
            if (MV_OK != MV_CC_SetFloatValue(camera_handle_, "AcquisitionFrameRate",
                                             static_cast<float>(acquisition_fps_))) {
                RCLCPP_WARN(this->get_logger(), "Failed to set AcquisitionFrameRate to %.1f",
                            acquisition_fps_);
            } else {
                RCLCPP_INFO(this->get_logger(), "相机出图帧率限制: %.1f fps", acquisition_fps_);
            }
        }

        // 打印相机侧的真实采集参数，便于诊断帧率异常（自动曝光/限速/带宽）
        logCameraState();

        // ---- CameraInfo：加载 + 尺寸校验（V-26），再决定发布方式 ----
        setupPublishers();

        if (MV_OK != MV_CC_StartGrabbing(camera_handle_)) {
            RCLCPP_FATAL(this->get_logger(), "MV_CC_StartGrabbing failed");
            releaseCamera();
            rclcpp::shutdown();
            return;
        }

        params_callback_handle_ = this->add_on_set_parameters_callback(
            std::bind(&HikCameraNode::parametersCallback, this, std::placeholders::_1));
        auditDeclaredParameters();

        capture_thread_ = std::thread(&HikCameraNode::captureLoop, this);
    }

    ~HikCameraNode() override {
        // 先让采集线程退出（V-25）：以前循环条件只有 rclcpp::ok()，作为组件被容器卸载时
        // rclcpp 并没有 shutdown，线程永远不退，join() 卡死
        stop_.store(true);
        if (capture_thread_.joinable()) {
            capture_thread_.join();
        }
        releaseCamera();
        RCLCPP_INFO(this->get_logger(), "HikCameraNode destroyed!");
    }

private:
    // yaml/launch 传入的键会被 automatically_declare_parameters_from_overrides 预声明，
    // 此时再调用 declare_parameter 会抛 ParameterAlreadyDeclaredException。
    // 已声明则直接读取现有值，未声明时才用默认值声明。
    //
    // 已知取舍：参数被 overrides 预声明时拿不到这里传入的自定义 descriptor，
    // 范围校验/描述会退化为默认值；与之前 has_parameter 守卫的行为一致，可接受。
    rclcpp::ParameterValue declareOrGet(
        const std::string& name, const rclcpp::ParameterValue& default_value,
        const rcl_interfaces::msg::ParameterDescriptor& desc =
            rcl_interfaces::msg::ParameterDescriptor()) {
        if (this->has_parameter(name)) return this->get_parameter(name).get_parameter_value();
        return this->declare_parameter(name, default_value, desc);
    }

    // ==================== 相机打开 ====================
    bool openCamera() {
        MV_CC_DEVICE_INFO_LIST device_list{};
        nRet_ = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &device_list);
        RCLCPP_INFO(this->get_logger(), "Found camera count = %d", device_list.nDeviceNum);

        while (device_list.nDeviceNum == 0 && rclcpp::ok()) {
            RCLCPP_ERROR(this->get_logger(), "No camera found!");
            RCLCPP_INFO(this->get_logger(), "Enum state: [%x]", nRet_);
            std::this_thread::sleep_for(std::chrono::seconds(1));
            nRet_ = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &device_list);
        }
        // 上面可能是因 rclcpp::ok() 变 false 而退出循环，此时 pDeviceInfo[0] 不可用
        if (!rclcpp::ok() || device_list.nDeviceNum == 0 ||
            device_list.pDeviceInfo[0] == nullptr) {
            RCLCPP_FATAL(this->get_logger(), "No camera available, abort");
            return false;
        }

        // 非空序列号：遍历全部设备精确匹配。空序列号：保持旧行为打开第一台。
        std::string actual_serials;
        auto selectDevice = [&]() -> const MV_CC_DEVICE_INFO* {
            const MV_CC_DEVICE_INFO* selected = nullptr;
            actual_serials.clear();
            if (device_list.pDeviceInfo == nullptr) return selected;
            for (unsigned int i = 0; i < device_list.nDeviceNum; ++i) {
                const MV_CC_DEVICE_INFO* dev = device_list.pDeviceInfo[i];
                const std::string serial = deviceSerialNumber(dev);
                const std::string model = deviceModelName(dev);

                if (!actual_serials.empty()) actual_serials += ", ";
                actual_serials += "[" + std::to_string(i) + "] '" +
                                  (serial.empty() ? std::string("<无序列号>") : serial) + "' (";
                actual_serials += model.empty() ? std::string("<未知型号>") : model;
                actual_serials += ")";

                if (serial_number_.empty()) {
                    if (i == 0) selected = dev;
                } else if (dev != nullptr && dev->nTLayerType == MV_USB_DEVICE &&
                           serial == serial_number_) {
                    selected = dev;
                }
            }
            return selected;
        };

        // 按序列号绑定但当前未枚举到时不要退出：相机可能后插，节点保持存活并每秒重枚举。
        // 只有 rclcpp 关闭时才离开循环；一旦匹配成功就继续走原来的打开流程。
        const MV_CC_DEVICE_INFO* selected_device = selectDevice();
        while (selected_device == nullptr && rclcpp::ok()) {
            RCLCPP_ERROR_THROTTLE(
                this->get_logger(), *this->get_clock(), 1000,
                "serial_number='%s' 未匹配到相机；实际枚举到 %u 台，序列号: [%s]；1s 后重试",
                serial_number_.c_str(), device_list.nDeviceNum, actual_serials.c_str());
            std::this_thread::sleep_for(std::chrono::seconds(1));
            device_list = MV_CC_DEVICE_INFO_LIST{};
            nRet_ = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &device_list);
            selected_device = selectDevice();
        }
        if (!rclcpp::ok() || selected_device == nullptr) {
            RCLCPP_WARN(this->get_logger(), "等待相机序列号 '%s' 时节点关闭",
                        serial_number_.c_str());
            return false;
        }

        if (MV_OK != MV_CC_CreateHandle(&camera_handle_, selected_device)) {
            RCLCPP_FATAL(this->get_logger(), "MV_CC_CreateHandle failed");
            camera_handle_ = nullptr;
            return false;
        }
        if (MV_OK != MV_CC_OpenDevice(camera_handle_)) {
            RCLCPP_FATAL(this->get_logger(), "MV_CC_OpenDevice failed (camera occupied?)");
            return false;
        }

        // 打印实际选中的相机：型号用于判断相机 ISP 能力，序列号用于确认双相机绑定正确。
        const std::string selected_serial = deviceSerialNumber(selected_device);
        const std::string selected_model = deviceModelName(selected_device);
        RCLCPP_INFO(this->get_logger(), "Camera opened: serial='%s' model='%s'",
                    selected_serial.c_str(), selected_model.c_str());
        if (MV_OK != MV_CC_GetImageInfo(camera_handle_, &img_info_)) {
            RCLCPP_FATAL(this->get_logger(), "MV_CC_GetImageInfo failed");
            return false;
        }
        image_msg_.data.reserve(static_cast<size_t>(img_info_.nHeightMax) * img_info_.nWidthMax * 3);
        image_msg_.header.frame_id = "camera_optical_frame";
        return true;
    }

    void releaseCamera() {
        if (!camera_handle_) return;
        MV_CC_StopGrabbing(camera_handle_);
        MV_CC_CloseDevice(camera_handle_);
        MV_CC_DestroyHandle(&camera_handle_);  // SDK 会把句柄置空
        camera_handle_ = nullptr;
    }

    void logCameraState() {
        MVCC_FLOATVALUE fv{};
        if (MV_OK == MV_CC_GetFloatValue(camera_handle_, "ExposureTime", &fv)) {
            RCLCPP_INFO(this->get_logger(), "相机实际曝光: %.1f us (range %.1f~%.1f)", fv.fCurValue,
                        fv.fMin, fv.fMax);
        }
        if (MV_OK == MV_CC_GetFloatValue(camera_handle_, "AcquisitionFrameRate", &fv)) {
            RCLCPP_INFO(this->get_logger(), "相机帧率设置: %.2f fps (range %.2f~%.2f)",
                        fv.fCurValue, fv.fMin, fv.fMax);
        }
        if (MV_OK == MV_CC_GetFloatValue(camera_handle_, "ResultingFrameRate", &fv)) {
            RCLCPP_INFO(this->get_logger(), "相机实际出图: %.2f fps", fv.fCurValue);
        }
        MVCC_INTVALUE_EX iv{};
        if (MV_OK == MV_CC_GetIntValueEx(camera_handle_, "AcquisitionFrameRateEnable", &iv)) {
            RCLCPP_INFO(this->get_logger(), "帧率限制开关: %lld", static_cast<long long>(iv.nCurValue));
        }
    }

    // ==================== 发布者（V-26：camera_info 尺寸校验）====================
    void setupPublishers() {
        camera_name_ = declareOrGet("camera_name", rclcpp::ParameterValue("narrow_stereo"))
                           .get<std::string>();
        camera_info_manager_ =
            std::make_unique<camera_info_manager::CameraInfoManager>(this, camera_name_);
        const std::string camera_info_url =
            declareOrGet("camera_info_url",
                         rclcpp::ParameterValue("package://hik_camera/config/camera_info.yaml"))
                .get<std::string>();

        camera_info_valid_ = false;
        if (camera_info_manager_->validateURL(camera_info_url)) {
            camera_info_manager_->loadCameraInfo(camera_info_url);
            camera_info_msg_ = camera_info_manager_->getCameraInfo();
            const unsigned int w = static_cast<unsigned int>(convert_param_.nWidth);
            const unsigned int h = static_cast<unsigned int>(convert_param_.nHeight);
            if (camera_info_msg_.width == w && camera_info_msg_.height == h) {
                camera_info_valid_ = true;
            } else {
                RCLCPP_ERROR(this->get_logger(),
                             "camera_info 标定尺寸 %ux%u 与相机实际输出 %ux%u 不一致："
                             "本次不发布 /image_raw/camera_info（只发图）。"
                             "请按 docs/相机标定指南.md 用当前分辨率重新标定并替换 %s",
                             camera_info_msg_.width, camera_info_msg_.height, w, h,
                             camera_info_url.c_str());
            }
        } else {
            RCLCPP_WARN(this->get_logger(), "Invalid camera info URL: %s", camera_info_url.c_str());
        }

        const rmw_qos_profile_t qos_profile =
            use_sensor_data_qos_ ? rmw_qos_profile_sensor_data : rmw_qos_profile_default;
        const rclcpp::QoS qos(rclcpp::QoSInitialization::from_rmw(qos_profile), qos_profile);
        if (camera_info_valid_) {
            camera_pub_ =
                image_transport::create_camera_publisher(this, "image_raw", qos.get_rmw_qos_profile());
            RCLCPP_INFO(this->get_logger(), "发布: /image_raw (+camera_info %ux%u) 与 /image_raw/jpeg",
                        camera_info_msg_.width, camera_info_msg_.height);
        } else {
            image_raw_pub_ = this->create_publisher<sensor_msgs::msg::Image>("image_raw", qos);
            RCLCPP_WARN(this->get_logger(),
                        "发布: /image_raw（不带 camera_info）与 /image_raw/jpeg");
        }
        // 同时发布 JPEG：1280x720 raw 每帧 2.76MB，经 Fast DDS 实测
        // 只有 2~6fps 能送达订阅端；JPEG 约 100KB，可以跟满相机帧率。
        compressed_pub_ = this->create_publisher<sensor_msgs::msg::CompressedImage>(
            "image_raw/jpeg", rclcpp::QoS(rclcpp::SensorDataQoS().keep_last(1)));
    }

    // ==================== 分辨率 / ROI / 像素格式 ====================
    // 显式设置 ROI 与像素格式
    // 不显式设置的话，输出格式取决于相机掉电前的状态：换相机/相机复位后分辨率变了，
    // 下游 dart_aim_node 的居中裁剪区域和按分辨率标定的偏移表就全偏了
    void configureImageFormat() {
        rcl_interfaces::msg::ParameterDescriptor desc;

        desc.description = "图像宽度，0 = 使用相机支持的最大值";
        const int cfg_width = static_cast<int>(
            declareOrGet("image_width", rclcpp::ParameterValue(0), desc).get<int64_t>());
        desc.description = "图像高度，0 = 使用相机支持的最大值";
        const int cfg_height = static_cast<int>(
            declareOrGet("image_height", rclcpp::ParameterValue(0), desc).get<int64_t>());
        // ── ROI 上移：把「裁剪」交给相机做，而不是让 CPU 收到全幅再裁 ──
        // 下游 dart_aim_node 本来就只取中心 crop_height 行。以前这里是相机吐
        // 1280x1024 全幅，主机再裁成 1280x720，等于白白传了 304 行无用数据、
        // 再在 CPU 上对全幅做去马赛克。现在让相机只输出需要的那 720 行：
        //   - USB 传输量降 30%
        //   - 主机去马赛克的像素数降 30%（实测 4.47ms -> 3.06ms，单线程）
        //   - 帧率还从 113fps 涨到 134fps
        // ROI 坐标与原来的软裁剪完全一致（偏移量取偶数，保持 Bayer CFA 相位，
        // 已实测逐像素一致），所以标定好的偏移表和模型输入都不用重做。
        desc.description = "ROI 宽度，0 = 不限（用 image_width）";
        const int roi_width = static_cast<int>(
            declareOrGet("roi_width", rclcpp::ParameterValue(0), desc).get<int64_t>());
        desc.description =
            "ROI 高度，0 = 不限（用 image_height）。设成下游实际只用的高度即可省掉无用行的传输与去马赛克";
        const int roi_height = static_cast<int>(
            declareOrGet("roi_height", rclcpp::ParameterValue(0), desc).get<int64_t>());
        desc.description = "ROI 水平偏移(像素)，-1 = 自动居中";
        const int roi_offset_x = static_cast<int>(
            declareOrGet("roi_offset_x", rclcpp::ParameterValue(-1), desc).get<int64_t>());
        desc.description = "ROI 垂直偏移(像素)，-1 = 自动居中。会自动向下取偶数以保持 Bayer 相位";
        const int roi_offset_y = static_cast<int>(
            declareOrGet("roi_offset_y", rclcpp::ParameterValue(-1), desc).get<int64_t>());

        MVCC_INTVALUE width_range{};
        MVCC_INTVALUE height_range{};
        if (MV_OK != MV_CC_GetIntValue(camera_handle_, "Width", &width_range) ||
            MV_OK != MV_CC_GetIntValue(camera_handle_, "Height", &height_range)) {
            RCLCPP_ERROR(this->get_logger(), "Failed to read Width/Height range, keep camera default");
            MV_CC_GetIntValue(camera_handle_, "Width", &width_range);
            MV_CC_GetIntValue(camera_handle_, "Height", &height_range);
            convert_param_.nWidth = width_range.nCurValue;
            convert_param_.nHeight = height_range.nCurValue;
            return;
        }

        unsigned int width = (cfg_width > 0) ? static_cast<unsigned int>(cfg_width) : width_range.nMax;
        unsigned int height =
            (cfg_height > 0) ? static_cast<unsigned int>(cfg_height) : height_range.nMax;
        width = std::min(std::max(width, width_range.nMin), width_range.nMax);
        height = std::min(std::max(height, height_range.nMin), height_range.nMax);

        // ROI 只能比传感器可视区域小。先把偏移清零、再按全幅设尺寸，
        // 否则从「上次的 ROI 状态」直接改尺寸会被相机的取值范围挡住。
        MV_CC_SetIntValue(camera_handle_, "OffsetX", 0);
        MV_CC_SetIntValue(camera_handle_, "OffsetY", 0);
        MV_CC_SetIntValue(camera_handle_, "Width", width);
        MV_CC_SetIntValue(camera_handle_, "Height", height);

        if (roi_width > 0 || roi_height > 0) {
            unsigned int rw = (roi_width > 0) ? static_cast<unsigned int>(roi_width) : width;
            unsigned int rh = (roi_height > 0) ? static_cast<unsigned int>(roi_height) : height;
            // 相机自身会再夹一次范围，这里先夹一次保证居中计算用的是合法值
            rw = std::min(std::max(rw, width_range.nMin), width);
            rh = std::min(std::max(rh, height_range.nMin), height);

            // 居中偏移向下取偶：Bayer 的 CFA 相位由 (x+y)%2 决定，
            // 奇数偏移会让整幅图相位翻转、去马赛克码得跟着换。
            // 本机相机的 Offset 步进本身就是 4，但别依赖这个。
            unsigned int ox =
                (roi_offset_x >= 0) ? static_cast<unsigned int>(roi_offset_x) : (width - rw) / 2;
            unsigned int oy =
                (roi_offset_y >= 0) ? static_cast<unsigned int>(roi_offset_y) : (height - rh) / 2;
            ox -= (ox % 2);
            oy -= (oy % 2);

            if (MV_OK == MV_CC_SetIntValue(camera_handle_, "Width", rw) &&
                MV_OK == MV_CC_SetIntValue(camera_handle_, "Height", rh) &&
                MV_OK == MV_CC_SetIntValue(camera_handle_, "OffsetX", ox) &&
                MV_OK == MV_CC_SetIntValue(camera_handle_, "OffsetY", oy)) {
                RCLCPP_INFO(this->get_logger(),
                            "相机硬件 ROI: %ux%u @ (%u,%u)（相机只输出下游要用的区域，"
                            "省掉无用行的 USB 传输与 CPU 去马赛克）",
                            rw, rh, ox, oy);
                width = rw;
                height = rh;
            } else {
                RCLCPP_WARN(this->get_logger(), "设置硬件 ROI 失败，回退到全幅 %ux%u", width,
                            height);
            }
        }

        desc.description = "像素格式: RGB8 / BGR8";
        const std::string fmt =
            declareOrGet("pixel_format", rclcpp::ParameterValue(std::string("RGB8")), desc)
                .get<std::string>();
        if (fmt == "BGR8") {
            convert_param_.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
            image_msg_.encoding = "bgr8";
        } else {
            if (fmt != "RGB8") {
                RCLCPP_ERROR(this->get_logger(), "Unsupported pixel_format '%s', fallback to RGB8",
                             fmt.c_str());
            }
            convert_param_.enDstPixelType = PixelType_Gvsp_RGB8_Packed;
            image_msg_.encoding = "rgb8";
        }
        // 必须用专用的 SetPixelFormat，不能用 MV_CC_SetEnumValue("PixelFormat")。
        //
        // 实测（本机海康相机）：SetEnumValue("PixelFormat", BGR8) 返回 MV_OK，
        // 但回读 + 实际收到的帧都是 BayerGB8（0x0108000A），也就是设置根本没生效。
        // 相机会继续吐原始 Bayer 马赛克数据，SDK 只好在 X5 的 CPU 上做去马赛克 ->
        // BGR8，那个节点 CPU 一度占到 68%，而这些活本该由相机自带的 ISP 完成。
        //
        // SDK 文档也写明：要设的值必须在 Get 返回的 nSupportValue 列表里，否则无效。
        // 所以先问支持列表，再校验，再设。
        MVCC_ENUMVALUE fmt_support{};
        bool want_supported = false;
        if (MV_OK == MV_CC_GetPixelFormat(camera_handle_, &fmt_support)) {
            std::string supported;
            for (unsigned int k = 0; k < fmt_support.nSupportedNum; ++k) {
                const unsigned int v = fmt_support.nSupportValue[k];
                if (v == static_cast<unsigned int>(convert_param_.enDstPixelType)) {
                    want_supported = true;
                }
                char tmp[64];
                snprintf(tmp, sizeof(tmp), " %s(0x%08x)",
                         pixelFormatName(static_cast<enum MvGvspPixelType>(v)), v);
                supported += tmp;
            }
            RCLCPP_INFO(this->get_logger(), "相机支持的像素格式:%s", supported.c_str());
        } else {
            RCLCPP_WARN(this->get_logger(), "MV_CC_GetPixelFormat failed, will still try to set");
        }

        if (!want_supported && fmt_support.nSupportedNum > 0) {
            RCLCPP_ERROR(this->get_logger(),
                         "相机不支持 %s 格式，无法把转换交给相机 ISP；"
                         "SDK 只能在 X5 的 CPU 上转换，CPU 占用会很高",
                         image_msg_.encoding.c_str());
        }

        const int set_ret = MV_CC_SetPixelFormat(
            camera_handle_, static_cast<unsigned int>(convert_param_.enDstPixelType));
        if (MV_OK != set_ret) {
            RCLCPP_ERROR(this->get_logger(), "MV_CC_SetPixelFormat failed (%#x), keep camera default",
                         static_cast<unsigned int>(set_ret));
        }

        // 用专用接口回读，确认真的生效了（这一步是本问题的关键判据）
        MVCC_ENUMVALUE pixel_format_now{};
        if (MV_OK == MV_CC_GetPixelFormat(camera_handle_, &pixel_format_now)) {
            camera_output_pixel_type_ = static_cast<enum MvGvspPixelType>(pixel_format_now.nCurValue);
            if (camera_output_pixel_type_ == convert_param_.enDstPixelType) {
                RCLCPP_INFO(this->get_logger(),
                            "相机 ISP 将直接输出 %s，取帧时不再做 CPU 像素转换",
                            image_msg_.encoding.c_str());
            } else {
                RCLCPP_WARN(this->get_logger(),
                            "相机实际输出 %s(0x%08x)，与目标 %s(0x%08x) 不一致，取帧时仍需 CPU 转换",
                            pixelFormatName(camera_output_pixel_type_),
                            static_cast<unsigned int>(camera_output_pixel_type_),
                            image_msg_.encoding.c_str(),
                            static_cast<unsigned int>(convert_param_.enDstPixelType));
            }
        } else {
            RCLCPP_WARN(this->get_logger(),
                        "MV_CC_GetPixelFormat failed, assume conversion may be needed");
        }

        MVCC_INTVALUE width_now{};
        MVCC_INTVALUE height_now{};
        MV_CC_GetIntValue(camera_handle_, "Width", &width_now);
        MV_CC_GetIntValue(camera_handle_, "Height", &height_now);
        convert_param_.nWidth = width_now.nCurValue;
        convert_param_.nHeight = height_now.nCurValue;
        RCLCPP_INFO(this->get_logger(), "Image format: %ux%u %s", width_now.nCurValue,
                    height_now.nCurValue, image_msg_.encoding.c_str());
    }

    // ==================== 曝光 / 增益 ====================
    void declareCameraParameters() {
        // Exposure time（整型参数，默认值保持整型字面量以维持参数类型）
        {
            rcl_interfaces::msg::ParameterDescriptor desc;
            MVCC_FLOATVALUE f_value{};
            desc.description = "Exposure time in microseconds";
            if (MV_OK == MV_CC_GetFloatValue(camera_handle_, "ExposureTime", &f_value)) {
                desc.integer_range.resize(1);
                desc.integer_range[0].step = 1;
                desc.integer_range[0].from_value = f_value.fMin;
                desc.integer_range[0].to_value = f_value.fMax;
            } else {
                RCLCPP_WARN(this->get_logger(), "Failed to read ExposureTime range");
            }
            const int64_t exposure_time =
                declareOrGet("exposure_time", rclcpp::ParameterValue(10000), desc).get<int64_t>();
            // 先关闭自动曝光：自动模式会随环境光拉长曝光（暗光下可到几十毫秒），
            // 帧率随之掉到 10~15fps，而且亮度漂移会让 HSV/模型检测不稳定。
            if (MV_OK != MV_CC_SetEnumValue(camera_handle_, "ExposureAuto",
                                            MV_EXPOSURE_AUTO_MODE_OFF)) {
                RCLCPP_WARN(this->get_logger(), "Failed to disable ExposureAuto");
            }
            if (MV_OK != MV_CC_SetFloatValue(camera_handle_, "ExposureTime",
                                             static_cast<float>(exposure_time))) {
                RCLCPP_ERROR(this->get_logger(), "Failed to set ExposureTime: %lld",
                             static_cast<long long>(exposure_time));
            }
            RCLCPP_INFO(this->get_logger(), "Exposure time: %lld us",
                        static_cast<long long>(exposure_time));
        }

        // Gain（浮点参数）
        {
            rcl_interfaces::msg::ParameterDescriptor desc;
            MVCC_FLOATVALUE f_value{};
            desc.description = "Gain";
            // 查询失败时 fCurValue 是 0，以前会把默认增益声明成 0.0（画面偏暗）；
            // 改成回退 8.0（与 camera_params.yaml 的标定值一致）
            bool range_ok = MV_OK == MV_CC_GetFloatValue(camera_handle_, "Gain", &f_value);
            if (range_ok) {
                desc.floating_point_range.resize(1);
                desc.floating_point_range[0].from_value = f_value.fMin;
                desc.floating_point_range[0].to_value = f_value.fMax;
            } else {
                RCLCPP_WARN(this->get_logger(),
                            "Failed to read Gain range, default gain falls back to 8.0");
            }
            // 默认值固定 8.0（与 camera_params.yaml 的标定值一致）：以前用相机回读的
            // fCurValue 当默认，查询失败时就成了 0.0（画面偏暗），而且回读值取决于相机掉电前状态
            const double gain =
                declareOrGet("gain", rclcpp::ParameterValue(8.0), desc).get<double>();
            // 同样关闭自动增益，保证成像稳定、帧率不受环境光影响
            if (MV_OK != MV_CC_SetEnumValue(camera_handle_, "GainAuto", MV_GAIN_MODE_OFF)) {
                RCLCPP_WARN(this->get_logger(), "Failed to disable GainAuto");
            }
            if (MV_OK != MV_CC_SetFloatValue(camera_handle_, "Gain", static_cast<float>(gain))) {
                RCLCPP_ERROR(this->get_logger(), "Failed to set Gain: %f", gain);
            }
            RCLCPP_INFO(this->get_logger(), "Gain: %f", gain);
        }
    }

    // ==================== 参数回调 ====================
    rcl_interfaces::msg::SetParametersResult parametersCallback(
        const std::vector<rclcpp::Parameter>& parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto& param : parameters) {
            const std::string& name = param.get_name();
            if (name == "exposure_time") {
                // exposure_time 声明为整型；兼容 double 下发，避免 as_int() 抛类型异常
                int64_t value = 0;
                if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
                    value = param.as_int();
                } else if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
                    value = static_cast<int64_t>(std::llround(param.as_double()));
                } else {
                    result.successful = false;
                    result.reason = "exposure_time must be an integer";
                    continue;
                }
                const int status = MV_CC_SetFloatValue(camera_handle_, "ExposureTime",
                                                       static_cast<float>(value));
                if (MV_OK != status) {
                    result.successful = false;
                    result.reason = "Failed to set exposure time, status = " + std::to_string(status);
                } else {
                    RCLCPP_INFO(this->get_logger(), "exposure_time -> %lld us",
                                static_cast<long long>(value));
                }
            } else if (name == "gain") {
                double value = 0.0;
                if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
                    value = param.as_double();
                } else if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
                    value = static_cast<double>(param.as_int());
                } else {
                    result.successful = false;
                    result.reason = "gain must be a number";
                    continue;
                }
                const int status = MV_CC_SetFloatValue(camera_handle_, "Gain", static_cast<float>(value));
                if (MV_OK != status) {
                    result.successful = false;
                    result.reason = "Failed to set gain, status = " + std::to_string(status);
                } else {
                    RCLCPP_INFO(this->get_logger(), "gain -> %.3f", value);
                }
            } else if (name == "use_sim_time") {
                // rclcpp 自己处理
            } else if (name.rfind("image_raw.", 0) == 0) {
                // image_transport 的插件开关：发布者创建时读一次，运行期改不生效
                result.successful = false;
                result.reason = name + " 只在启动时生效，修改后请重启节点";
            } else if (restart_required_params_.count(name) > 0) {
                // 这些参数只在构造时读一次（ROI/格式/帧率/QoS 等），运行期改了不会有任何效果；
                // 明确拒绝比"接受了但没生效"更不容易误导人
                result.successful = false;
                result.reason = name + " 只在启动时生效，修改后请重启节点";
            } else {
                result.successful = false;
                result.reason = "Unknown parameter: " + name;
            }
        }
        return result;
    }

    // ==================== 采集线程 ====================
    void captureLoop() {
        RCLCPP_INFO(this->get_logger(), "Publishing image!");
        MV_FRAME_OUT out_frame{};
        while (!stop_.load() && rclcpp::ok()) {
            nRet_ = MV_CC_GetImageBuffer(camera_handle_, &out_frame, 1000);
            if (MV_OK != nRet_) {
                RCLCPP_WARN(this->get_logger(), "Get buffer failed! nRet: [%x]", nRet_);
                const int stop_ret = MV_CC_StopGrabbing(camera_handle_);
                const int start_ret = MV_CC_StartGrabbing(camera_handle_);
                if (MV_OK != stop_ret || MV_OK != start_ret) {
                    RCLCPP_ERROR(this->get_logger(),
                                 "Failed to restart grabbing (stop=%#x start=%#x)", stop_ret,
                                 start_ret);
                }
                if (++fail_count_ > 5) {
                    RCLCPP_FATAL(this->get_logger(), "Camera failed!");
                    rclcpp::shutdown();
                    break;
                }
                continue;
            }
            fail_count_ = 0;
            handleFrame(out_frame);
            MV_CC_FreeImageBuffer(camera_handle_, &out_frame);
        }
    }

    // 节点侧限速（V-11）：publish_fps>0 时按 0.9x 周期容忍。
    // 相机侧已经用 AcquisitionFrameRate 限过一次；两边周期接近（33.3ms vs 33ms）时若做
    // 严格比较会出现"丢一帧"的拍频（偶发 15fps），所以留 10% 容忍。
    bool publishDue() {
        if (publish_fps_ <= 0) return true;
        const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(1.0 / static_cast<double>(publish_fps_)));
        const auto now = std::chrono::steady_clock::now();
        const auto tol = period - period / 10;
        if (last_pub_time_.time_since_epoch().count() != 0 && (now - last_pub_time_) < tol) {
            return false;
        }
        last_pub_time_ = now;
        return true;
    }

    void handleFrame(MV_FRAME_OUT& out_frame) {
        // 发布限速：未到发布时刻直接释放缓冲，连 Bayer->BGR 转换都省掉
        if (!publishDue()) return;

        // 有人订阅才做转换与序列化（V-11）：
        //   raw 2.76MB/帧，Foxglove 不连时没必要序列化；JPEG 也只在有订阅者时编码
        const bool want_raw = camera_pub_ ? (camera_pub_.getNumSubscribers() > 0)
                                          : (image_raw_pub_ &&
                                             image_raw_pub_->get_subscription_count() > 0);
        const bool want_jpeg = compressed_pub_ && compressed_pub_->get_subscription_count() > 0;
        if (!want_raw && !want_jpeg) return;

        // set image dimensions and allocate buffer BEFORE conversion
        image_msg_.height = out_frame.stFrameInfo.nHeight;
        image_msg_.width = out_frame.stFrameInfo.nWidth;
        image_msg_.step = out_frame.stFrameInfo.nWidth * 3;
        const size_t need = static_cast<size_t>(image_msg_.width) * image_msg_.height * 3;
        // 尺寸不变就别 resize：resize 变大时会把新增部分清零，
        // 分辨率固定的情况下这每帧都是白做的 memset
        if (image_msg_.data.size() != need) {
            image_msg_.data.resize(need);
        }

        // 三条路径扁平化分发，避免深层嵌套：
        //   1) 相机已输出目标格式 -> 直拷
        //   2) Bayer/Mono 且 OpenCV 能处理 -> OpenCV 去马赛克
        //   3) 其它 -> SDK 转换
        const auto src_type = static_cast<enum MvGvspPixelType>(out_frame.stFrameInfo.enPixelType);
        const int cv_code = use_opencv_demosaic_ ? opencvConvFor(src_type) : -1;
        bool frame_ok = true;

        if (src_type == convert_param_.enDstPixelType) {
            // 相机已经输出目标格式：只搬内存，不做任何像素运算
            const size_t n = std::min(need, static_cast<size_t>(out_frame.stFrameInfo.nFrameLen));
            std::memcpy(image_msg_.data.data(), out_frame.pBufAddr, n);
            if (!zero_copy_logged_) {
                zero_copy_logged_ = true;
                RCLCPP_INFO(this->get_logger(),
                            "取帧走直拷路径：相机 ISP 已输出 %s，CPU 不做像素运算",
                            image_msg_.encoding.c_str());
            }
        } else if (cv_code >= 0 && out_frame.stFrameInfo.nWidth >= 4 &&
                   out_frame.stFrameInfo.nHeight >= 4) {
            // Bayer/Mono -> OpenCV 去马赛克（SIMD，比 SDK 快约 5 倍）
            // 直接在 SDK 缓存和 ROS 消息上开视图，全程不额外分配内存
            cv::Mat bayer(static_cast<int>(out_frame.stFrameInfo.nHeight),
                          static_cast<int>(out_frame.stFrameInfo.nWidth), CV_8UC1,
                          out_frame.pBufAddr, static_cast<size_t>(out_frame.stFrameInfo.nWidth));
            cv::Mat bgr(image_msg_.height, image_msg_.width, CV_8UC3, image_msg_.data.data(),
                        static_cast<size_t>(image_msg_.step));
            const auto t0 = std::chrono::steady_clock::now();
            if (cv_code == cv::COLOR_GRAY2BGR) {
                cv::cvtColor(bayer, bgr, cv_code);  // 灰度没有马赛克排列
            } else {
                cv::demosaicing(bayer, bgr, cv_code);
            }
            // 注意：OpenCV 的去马赛核（COLOR_Bayer*2BGR / COLOR_GRAY2BGR）
            // 产出的**永远是 BGR 通道顺序**。如果配置里要的是 RGB8，
            // 这里的字节其实是 BGR，encoding 必须如实写 bgr8，
            // 否则下游按 encoding 解释就会红蓝颠倒。
            // 这里不改字节顺序（那要多一遍全图转换，正是要省掉的 CPU）；
            // 需要 RGB8 的下游用 cv_bridge 转一次即可。
            image_msg_.encoding = "bgr8";
            if (!bgr_order_warned_) {
                bgr_order_warned_ = true;
                if (PixelType_Gvsp_RGB8_Packed == convert_param_.enDstPixelType) {
                    RCLCPP_WARN(this->get_logger(),
                                "相机不支持 ISP 直出 BGR8，已在 CPU 上用 OpenCV 去马赛克；"
                                "OpenCV 只能产出 BGR，故实际 encoding 为 bgr8"
                                "（pixel_format: RGB8 在这条路径上不生效，"
                                "需要 RGB 顺序请在下游用 cv_bridge 转换）");
                }
            }
            const double ms = std::chrono::duration<double, std::milli>(
                                  std::chrono::steady_clock::now() - t0)
                                  .count();
            demosaic_ms_avg_ = demosaic_ms_avg_ * 0.9 + ms * 0.1;
            if (!demosaic_logged_) {
                demosaic_logged_ = true;
                RCLCPP_INFO(this->get_logger(),
                            "取帧走 OpenCV 路径 %s -> bgr8（单帧 %.2f ms，滑动平均 %.2f ms）",
                            pixelFormatName(src_type), ms, demosaic_ms_avg_);
            }
        } else {
            // 回退：OpenCV 处理不了的格式才用 SDK 转换
            if (!convert_warned_) {
                convert_warned_ = true;
                RCLCPP_WARN(this->get_logger(),
                            "相机输出 %s(0x%08x)，%s，走 SDK 转换（比 OpenCV 慢约 5 倍）",
                            pixelFormatName(src_type), static_cast<unsigned int>(src_type),
                            use_opencv_demosaic_ ? "OpenCV 处理不了" : "参数指定用 SDK");
            }
            convert_param_.pDstBuffer = image_msg_.data.data();
            convert_param_.nDstBufferSize = static_cast<unsigned int>(image_msg_.data.size());
            convert_param_.pSrcData = out_frame.pBufAddr;
            convert_param_.nSrcDataLen = out_frame.stFrameInfo.nFrameLen;
            convert_param_.enSrcPixelType = out_frame.stFrameInfo.enPixelType;
            convert_param_.nWidth = out_frame.stFrameInfo.nWidth;
            convert_param_.nHeight = out_frame.stFrameInfo.nHeight;
            if (MV_OK != MV_CC_ConvertPixelType(camera_handle_, &convert_param_)) {
                frame_ok = false;
                if (!convert_failed_) {
                    convert_failed_ = true;
                    RCLCPP_ERROR(this->get_logger(),
                                 "MV_CC_ConvertPixelType failed (src=%#x dst=%#x %ux%u), dropping frames",
                                 static_cast<unsigned int>(convert_param_.enSrcPixelType),
                                 static_cast<unsigned int>(convert_param_.enDstPixelType),
                                 convert_param_.nWidth, convert_param_.nHeight);
                }
            } else {
                convert_failed_ = false;
            }
        }
        if (!frame_ok) return;

        image_msg_.header.stamp = this->now();

        if (want_raw) {
            if (camera_pub_) {
                camera_info_msg_.header = image_msg_.header;
                camera_pub_.publish(image_msg_, camera_info_msg_);
            } else if (image_raw_pub_) {
                image_raw_pub_->publish(image_msg_);
            }
        }

        // 发布 JPEG（dart_aim 订阅这个；Foxglove 也可以直接看）
        if (want_jpeg) {
            cv::Mat bgr(image_msg_.height, image_msg_.width, CV_8UC3, image_msg_.data.data(),
                        image_msg_.step);
            std::vector<unsigned char> jbuf;
            const std::vector<int> jparams = {cv::IMWRITE_JPEG_QUALITY, jpeg_quality_};
            if (cv::imencode(".jpg", bgr, jbuf, jparams)) {
                sensor_msgs::msg::CompressedImage cmsg;
                cmsg.header = image_msg_.header;
                cmsg.format = "jpeg";
                cmsg.data = std::move(jbuf);
                compressed_pub_->publish(cmsg);
            }
        }

        // 统计实际发布循环频率：与相机内部的 ResultingFrameRate 对照，
        // 若明显更低说明 publish（DDS 背压）或取帧阻塞。
        ++stat_count_;
        const auto now_stat = std::chrono::steady_clock::now();
        if (now_stat - stat_start_ >= std::chrono::seconds(10)) {
            const double sec = std::chrono::duration<double>(now_stat - stat_start_).count();
            RCLCPP_INFO(this->get_logger(), "相机发布循环: %.1f fps",
                        static_cast<double>(stat_count_) / sec);
            stat_count_ = 0;
            stat_start_ = now_stat;
        }
    }

    // ==================== 成员 ====================
    // yaml 里写错名字的键不再静默失效（V-38）：启动时点名。
    // 已知的键 = 本节点声明的全部参数 + image_transport 的插件开关 + use_sim_time
    void auditDeclaredParameters() {
        std::set<std::string> known = restart_required_params_;
        known.insert("exposure_time");
        known.insert("gain");
        known.insert("use_sim_time");
        for (const char* suffix : {"enable_pub_plugins", "disable_pub_plugins"}) {
            known.insert(std::string("image_raw.") + suffix);
        }
        for (const auto& name : this->list_parameters({}, 0).names) {
            if (known.count(name) == 0) {
                RCLCPP_WARN(this->get_logger(),
                            "参数 '%s' 不被本节点使用（yaml 键名拼错？）", name.c_str());
            }
        }
    }

    // 只在构造时读取的参数：运行期 set 会被拒绝（见 parametersCallback）
    static std::set<std::string> makeRestartRequiredParams() {
        return {"use_sensor_data_qos", "demosaic_backend", "demosaic_threads", "publish_fps",
                "acquisition_fps", "jpeg_quality", "image_width", "image_height", "roi_width",
                "roi_height", "roi_offset_x", "roi_offset_y", "pixel_format", "camera_name",
                "camera_info_url", "serial_number"};
    }

    // change CompressedImage to Image (we publish raw images, not compressed)
    sensor_msgs::msg::Image image_msg_;

    image_transport::CameraPublisher camera_pub_;  // camera_info 有效时：image_transport 组合发布
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_raw_pub_;  // 否则只发图
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_pub_;

    int nRet_ = MV_OK;
    void* camera_handle_ = nullptr;  // 必须初始化：构造中途失败时析构函数会判空
    MV_IMAGE_BASIC_INFO img_info_{};
    MV_CC_PIXEL_CONVERT_PARAM convert_param_{};

    std::string camera_name_;
    std::string serial_number_;  // 空=打开枚举到的第一台；非空=按序列号选择
    std::unique_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;
    sensor_msgs::msg::CameraInfo camera_info_msg_;
    bool camera_info_valid_ = false;

    // 参数
    bool use_sensor_data_qos_ = true;
    bool use_opencv_demosaic_ = true;  // 转换后端: true=OpenCV, false=SDK
    int publish_fps_ = 0;              // 节点侧限速，0=不限
    double acquisition_fps_ = 30.0;    // 相机侧限速，0=不限
    int jpeg_quality_ = 80;
    const std::set<std::string> restart_required_params_ = makeRestartRequiredParams();

    // 采集线程状态
    std::thread capture_thread_;
    std::atomic<bool> stop_{false};
    std::chrono::steady_clock::time_point last_pub_time_{};
    int fail_count_ = 0;  // 连续取帧失败次数（以前拼成 fail_conut_）

    // 一次性日志开关 / 统计
    bool convert_failed_ = false;       // 像素转换失败只记一次日志，避免刷屏
    bool zero_copy_logged_ = false;     // 直拷路径提示只记一次
    bool convert_warned_ = false;       // 回退路径警告只记一次
    bool demosaic_logged_ = false;      // OpenCV 转换路径提示只记一次
    bool bgr_order_warned_ = false;     // 「要 RGB8 但实际只能 BGR」提示只记一次
    enum MvGvspPixelType camera_output_pixel_type_ = PixelType_Gvsp_Undefined;
    double demosaic_ms_avg_ = 0.0;      // 去马赛克耗时滑动平均，用于观察余量
    int stat_count_ = 0;
    std::chrono::steady_clock::time_point stat_start_{std::chrono::steady_clock::now()};

    OnSetParametersCallbackHandle::SharedPtr params_callback_handle_;
};

}  // namespace hik_camera

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(hik_camera::HikCameraNode)
