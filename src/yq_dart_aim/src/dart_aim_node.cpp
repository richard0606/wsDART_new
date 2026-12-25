// dart_aim_node：飞镖视觉瞄准主节点
//
// 数据流：相机 JPEG/raw → 裁剪 → HSV 或 模型检测 → 目标选择 → 像素误差 → 串口下发
//                                                              └→ /dart_debug 调试图（异步线程编码）
//
// 线程模型（重要）：main() 用单线程执行器 rclcpp::spin(node)。
//   - 图像回调、参数回调、调参命令、相机参数同步全都在**同一个执行器线程**里跑，
//     所以 image_params_ / offset_lookup_ 这些状态不需要加锁。
//   - 任何地方都不能在执行器线程里同步等待服务响应（future.wait_for），
//     否则响应永远没有机会被同一个线程取回 —— 这就是以前相机参数 GET/SET 必超时的根因（V-01）。
//   - 推理（ModelDetector）、串口收发（SerialManager）、调参 I/O（ParamTuner）、
//     调试图编码（debug_thread_）各自有独立线程，与执行器线程之间只通过锁/原子量交换数据。
//
// 配置分层（V-02）：
//   <包 share>/config/params.yaml            打包默认值（只读，随 colcon build 更新）
//   <包 share>/config/profiles/<platform>.yaml   按平台的差异项（launch 里选）
//   $DART_CONFIG_DIR/params_runtime.yaml      运行时覆盖层，调参 SAVE 的唯一写入目标
//   $DART_CONFIG_DIR/camera_params_runtime.yaml 相机参数覆盖层（hik_camera.launch.py 叠加）
//   预设目录：$DART_CONFIG_DIR/presets（用户）+ <包 share>/presets（内置）

#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/header.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rcl_interfaces/msg/parameter_value.hpp>
#include <rcl_interfaces/msg/parameter.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>

#include <opencv2/opencv.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "yq_dart_aim/param_registry.hpp"
#include "yq_dart_aim/param_tuner.hpp"
#include "yq_dart_aim/yaml_writer.hpp"
#include "yq_dart_aim/common/types.hpp"
#include "yq_dart_aim/common/constants.hpp"
#include "yq_dart_aim/image_processor.hpp"
#include "yq_dart_aim/target_detector.hpp"
#include "yq_dart_aim/model_detector.hpp"
#include "yq_dart_aim/sg_filter.hpp"
#include "yq_dart_aim/coordinate_calculator.hpp"
#include "yq_dart_aim/serial_manager.hpp"
#include "yq_dart_aim/msg/dart_detection.hpp"
#include "yq_dart_aim/msg/mcu_state.hpp"

namespace {

using yq_dart_aim::ParamMeta;
using yq_dart_aim::ParamType;
using yq_dart_aim::ParamValue;
using yq_dart_aim::YamlValue;

yq_dart_aim::ParamValue::Type valueTypeOf(ParamType t) {
    switch (t) {
        case ParamType::kInt: return ParamValue::Type::kInt;
        case ParamType::kDouble: return ParamValue::Type::kDouble;
        case ParamType::kBool: return ParamValue::Type::kBool;
        case ParamType::kString: return ParamValue::Type::kString;
    }
    return ParamValue::Type::kDouble;
}

// 注册表的 def 文本 -> rclcpp::Parameter（yaml 没给值时用它兜底）
rclcpp::Parameter parameterFromText(const std::string& name, ParamType type, const std::string& text) {
    bool ok = false;
    const ParamValue v = ParamValue::fromString(text, valueTypeOf(type), &ok);
    switch (type) {
        case ParamType::kInt:
            return rclcpp::Parameter(name, ok ? static_cast<int64_t>(v.i) : static_cast<int64_t>(0));
        case ParamType::kDouble:
            return rclcpp::Parameter(name, ok ? v.d : 0.0);
        case ParamType::kBool:
            return rclcpp::Parameter(name, ok && v.b);
        case ParamType::kString:
        default:
            return rclcpp::Parameter(name, text);
    }
}

rclcpp::Parameter parameterFromValue(const std::string& name, const ParamValue& v) {
    switch (v.type) {
        case ParamValue::Type::kInt:
            return rclcpp::Parameter(name, static_cast<int64_t>(v.i));
        case ParamValue::Type::kDouble:
            return rclcpp::Parameter(name, v.d);
        case ParamValue::Type::kBool:
            return rclcpp::Parameter(name, v.b);
        case ParamValue::Type::kString:
        default:
            return rclcpp::Parameter(name, v.s);
    }
}

rcl_interfaces::msg::ParameterValue parameterValueFrom(const ParamValue& v) {
    rcl_interfaces::msg::ParameterValue pv;
    switch (v.type) {
        case ParamValue::Type::kInt:
            pv.type = rclcpp::ParameterType::PARAMETER_INTEGER;
            pv.integer_value = static_cast<int64_t>(v.i);
            break;
        case ParamValue::Type::kDouble:
            pv.type = rclcpp::ParameterType::PARAMETER_DOUBLE;
            pv.double_value = v.d;
            break;
        case ParamValue::Type::kBool:
            pv.type = rclcpp::ParameterType::PARAMETER_BOOL;
            pv.bool_value = v.b;
            break;
        case ParamValue::Type::kString:
        default:
            pv.type = rclcpp::ParameterType::PARAMETER_STRING;
            pv.string_value = v.s;
            break;
    }
    return pv;
}

YamlValue yamlFromValue(ParamType type, const ParamValue& v) {
    switch (type) {
        case ParamType::kInt: return YamlValue::makeInt(v.i);
        case ParamType::kDouble: return YamlValue::makeDouble(v.d);
        case ParamType::kBool: return YamlValue::makeBool(v.b);
        case ParamType::kString:
        default: return YamlValue::makeString(v.s);
    }
}

std::string trimStr(const std::string& s) {
    const size_t b = s.find_first_not_of(" \t\r\n");
    if (b == std::string::npos) return "";
    const size_t e = s.find_last_not_of(" \t\r\n");
    return s.substr(b, e - b + 1);
}

// 参数值读取：参数可能被 yaml 整数字面量声明成 INTEGER（注册表要求 double）或反过来，
// 直接 as_double()/as_int() 遇到类型不符会抛 ParameterTypeException 把回调炸掉，这里统一容错
int64_t paramAsInt(const rclcpp::Parameter& p) {
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
        return static_cast<int64_t>(std::llround(p.as_double()));
    }
    return p.as_int();  // 类型不是 INTEGER/DOUBLE 时抛 ParameterTypeException，明确报错
}
double paramAsDouble(const rclcpp::Parameter& p) {
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        return static_cast<double>(p.as_int());
    }
    return p.as_double();
}

}  // namespace

class DartAimNode : public rclcpp::Node {
public:
  explicit DartAimNode(const rclcpp::NodeOptions& options) : Node("dart_aim_node", options) {
    // ==================== 参数声明（注册表驱动，V-37/V-38）====================
    declareParameters();

    // ==================== ROS 接口 ====================
    debug_pub_ = this->create_publisher<geometry_msgs::msg::Point>("/dart_debug", 10);
    // 只发布压缩图像，不发布未压缩的 sensor_msgs::Image
    compressed_image_pub_ = this->create_publisher<sensor_msgs::msg::CompressedImage>(
        "/dart_debug/image_compressed", 10);
    compressed_mask_pub_ = this->create_publisher<sensor_msgs::msg::CompressedImage>(
        "/dart_debug/mask_compressed", 10);
    model_debug_compressed_pub_ = this->create_publisher<sensor_msgs::msg::CompressedImage>(
        "/model_debug/image_compressed", 10);
    // 串口镜像话题仅在直连模式（use_serial=true）创建；unified 下串口归 fusion
    // 独占，不创建 publisher 让 /serial、/serial_debug 彻底从话题树消失。
    if (this->get_parameter("use_serial").as_bool()) {
      serial_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("/serial", 10);
      serial_debug_pub_ = this->create_publisher<std_msgs::msg::String>("/serial_debug", 10);
    }
    detection_pub_ = this->create_publisher<yq_dart_aim::msg::DartDetection>(
        getString("detection_topic"), 10);
    // 心跳：进程活着且执行器没卡死时每 HEARTBEAT_MS 发一帧，看门狗用它判断"活着但卡死"
    heartbeat_pub_ = this->create_publisher<std_msgs::msg::Header>("/dart_aim/heartbeat", 10);
    heartbeat_timer_ = this->create_wall_timer(std::chrono::milliseconds(yq_dart_aim::HEARTBEAT_MS),
                                               [this]() { publishHeartbeat(); });

    if (getBool("enable_record")) setupRecordTopics();

    createImageSubscription(getString("image_topic"), getString("image_topic_compressed"));

    // 参数变更回调
    param_cb_handle_ = this->add_on_set_parameters_callback(
        std::bind(&DartAimNode::onParamChange, this, std::placeholders::_1));

    // ==================== 参数缓存 ====================
    updateCachedParams();

    // ==================== 串口初始化 ====================
    serial_manager_.setLogCallback([this](yq_dart_aim::LogLevel level, const std::string& message) {
      switch (level) {
        case yq_dart_aim::LogLevel::DEBUG:
          RCLCPP_DEBUG(this->get_logger(), "%s", message.c_str());
          break;
        case yq_dart_aim::LogLevel::INFO:
          RCLCPP_INFO(this->get_logger(), "%s", message.c_str());
          break;
        case yq_dart_aim::LogLevel::WARN:
          RCLCPP_WARN(this->get_logger(), "%s", message.c_str());
          break;
        case yq_dart_aim::LogLevel::ERROR:
          RCLCPP_ERROR(this->get_logger(), "%s", message.c_str());
          break;
      }
    });
    serial_manager_.setRxTimeoutMs(getInt("serial_rx_timeout_ms"));
    serial_manager_.initialize(getString("usart_port"), static_cast<int>(getInt("bound_rate")));
    // 调参口也要从下位机的自动重连扫描里排除：
    // 否则 MCU 没插上时，scanAvailableACMPorts() 会把 USB-TTL(/dev/ttyACM1)
    // 当成下位机口打开，然后 send() 往里写二进制视觉协议 ——
    // 调参通道按行读 ASCII，会被二进制包打乱。
    serial_manager_.setExcludedPort(tunePortDevice());
    use_serial_.store(getBool("use_serial"));
    serial_manager_.setEnabled(use_serial_.load());
    if (use_serial_.load()) serial_manager_.startMonitoring();

    // ==================== MCU 状态来源 ====================
    // use_serial=true 走旧串口路径；false 时由融合节点统一持有串口，
    // 本节点只订阅它转发的 McuState。两个来源都通过 getMcuStatus() 读取。
    if (!use_serial_.load()) {
      mcu_state_sub_ = this->create_subscription<yq_dart_aim::msg::McuState>(
          getString("mcu_state_topic"), 10,
          std::bind(&DartAimNode::onMcuState, this, std::placeholders::_1));
      RCLCPP_INFO(this->get_logger(), "MCU 状态源: %s (McuState)",
                  getString("mcu_state_topic").c_str());
    }

    // ==================== 模型检测器初始化 ====================
    // use_model_ 表示"用户是否要求模型模式"，加载失败不会把它改回 false，
    // 否则改好模型路径后不会再自动重试；实际是否在跑模型看 model_detector_.isReady()
    use_model_.store(getBool("use_model"));
    if (use_model_.load()) {
      tryEnableModel();  // 加载失败会明确报错并退回 HSV（不再静默降级）
    } else {
      RCLCPP_INFO(this->get_logger(), "模型模式未启用（use_model=false），使用 HSV");
    }

    // ==================== 启动自检：未知参数 / 类型不一致告警 ====================
    auditDeclaredParameters();
    logEffectiveParameters();

    RCLCPP_INFO(this->get_logger(),
                "DartAimNode started (p_err=%.2f, mode=%s, config_dir=%s, runtime_yaml=%s)",
                calc_params_.p_err, currentModeName(), configDir().c_str(),
                runtimeYamlPath().c_str());

    // 启动调试发布线程
    debug_thread_ = std::thread(&DartAimNode::debugPublishLoop, this);

    // 串口调参服务（独立于下位机通信的第二个通道，给非技术人员用）
    startParamTuner();
  }

  ~DartAimNode() override {
    // 显式按序停（V-33）：先把会回调进本节点的定时器全部撤掉，再停线程，
    // 最后才停串口/模型，避免线程在对象析构途中还碰已销毁的成员
    tuner_timer_.reset();
    cam_sync_timer_.reset();
    heartbeat_timer_.reset();
    model_reload_timer_.reset();
    tuner_.stop();

    stop_debug_.store(true);
    new_debug_frame_.store(true);  // 唤醒线程
    if (debug_thread_.joinable()) debug_thread_.join();

    model_detector_.unloadModel();
    serial_manager_.stopMonitoring();
  }

  // ==================== 串口调参 ====================
  void startParamTuner() {
    const std::string port = getString("tune_port");
    const int baud = static_cast<int>(getInt("tune_baud"));
    if (port.empty()) {
      RCLCPP_INFO(this->get_logger(), "调参通道未启用（tune_port 为空）");
      return;
    }
    // 防呆：调参通道绝不能和下位机 MCU 用同一个串口。
    // 万一配错（两个设备路径写法不同但指向同一个设备），宁可不开调参，
    // 也不能往 MCU 视觉协议链路上发 ASCII/JSON。
    const std::string mcu_port = getString("usart_port");
    if (!mcu_port.empty() && yq_dart_aim::sameDevicePath(tunePortDevice(), mcu_port)) {
      RCLCPP_ERROR(this->get_logger(),
                   "tune_port(%s) 和下位机 usart_port(%s) 是同一个设备，"
                   "为避免污染 MCU 视觉协议，调参服务未启动。请给调参换个口"
                   "（USB-TTL: /dev/ttyACM1；板载串口: /dev/ttyS1；或用 tcp:8766 走网络）",
                   port.c_str(), mcu_port.c_str());
      return;
    }
    // 相机参数在相机节点上：1Hz 异步拉取进缓存（见 camSyncTick），
    // SET 走异步服务调用 + 回调补答应答（见 remoteSet）。全程不在执行器线程里等任何东西。
    // camera_node 指定联动的相机节点 FQN（双相机时短焦实例指向 /wide/hik_camera_wide）。
    camera_node_ = this->get_parameter("camera_node").as_string();
    cam_get_client_ = this->create_client<rcl_interfaces::srv::GetParameters>(
        camera_node_ + "/get_parameters");
    cam_set_client_ = this->create_client<rcl_interfaces::srv::SetParameters>(
        camera_node_ + "/set_parameters");
    cam_sync_timer_ = this->create_wall_timer(std::chrono::milliseconds(1000),
                                              [this]() { camSyncTick(); });

    const bool started = tuner_.start(
        port, baud,
        [this](const std::string& name, ParamValue* out) { return tunerGet(name, out); },
        [this](const std::string& name, const ParamValue& v, std::string* err, bool* deferred) {
          return tunerSet(name, v, err, deferred);
        },
        [this]() { return tunerStatus(); },
        [this](std::string* err) { return tunerSave(err); },
        [this]() { return listPresets(); },
        [this](const std::string& name, std::string* err) { return loadPreset(name, err); });

    if (started) {
      RCLCPP_INFO(this->get_logger(), "调参服务已启动: %s @ %d baud（PC 端用 tools/tune.py）",
                  port.c_str(), baud);
      // 命令必须在执行器线程里跑：tunerGet/tunerSet 会碰 rclcpp 的参数接口，
      // 而串口 I/O 在 ParamTuner 自己的线程上。若在那边直接执行，
      // 就会和图像回调、参数回调并发读写同一份状态（未定义行为）。
      tuner_timer_ = this->create_wall_timer(std::chrono::milliseconds(10),
                                             [this]() { drainTunerQueue(); });
    } else {
      RCLCPP_WARN(this->get_logger(), "调参服务启动失败: %s", port.c_str());
    }
  }

  // 从 I/O 线程取出待执行的调参命令，在执行器线程里处理，再把应答交回去
  void drainTunerQueue() {
    if (!tuner_timer_) return;
    // 相机参数 SET 的应答要等异步回调；协议是一问一答，这期间不弹下一条命令
    if (remote_pending_.load()) return;
    std::string line;
    // 每轮最多处理若干条，避免连续灌命令时把这一轮定时器占满、饿死图像回调
    for (int i = 0; i < 8 && tuner_.popPendingCmd(&line); ++i) {
      const std::string reply = tuner_.handleLine(line);
      // 空串 = 应答由节点在异步回调里补发（相机参数 SET），这里不再发任何东西
      if (!reply.empty()) tuner_.pushReply(reply);
      if (remote_pending_.load()) break;
    }
  }

  // ---- 参数读取（tuner 的 Getter；零阻塞）----
  bool tunerGet(const std::string& name, ParamValue* out) {
    const ParamMeta* meta = yq_dart_aim::findParam(name);
    if (meta == nullptr) return false;

    if (meta->owner == yq_dart_aim::ParamOwner::kHikCamera) {
      return camCacheGet(name, meta->type, out);
    }
    if (!this->has_parameter(name)) return false;
    const rclcpp::Parameter p = this->get_parameter(name);
    switch (p.get_type()) {
      case rclcpp::ParameterType::PARAMETER_INTEGER:
        out->type = ParamValue::Type::kInt;
        out->i = paramAsInt(p);
        return true;
      case rclcpp::ParameterType::PARAMETER_DOUBLE:
        out->type = ParamValue::Type::kDouble;
        out->d = paramAsDouble(p);
        return true;
      case rclcpp::ParameterType::PARAMETER_BOOL:
        out->type = ParamValue::Type::kBool;
        out->b = p.as_bool();
        return true;
      case rclcpp::ParameterType::PARAMETER_STRING:
        out->type = ParamValue::Type::kString;
        out->s = p.as_string();
        return true;
      default:
        return false;
    }
  }

  // ---- 参数写入（tuner 的 Setter）----
  bool tunerSet(const std::string& name, const ParamValue& v, std::string* err, bool* deferred) {
    *deferred = false;
    const ParamMeta* meta = yq_dart_aim::findParam(name);
    if (meta == nullptr) {
      *err = "没有这个参数";
      return false;
    }
    if (meta->owner == yq_dart_aim::ParamOwner::kHikCamera) {
      return remoteSet(name, v, meta->type, err, deferred);
    }
    if (!this->has_parameter(name)) {
      *err = "参数未声明";
      return false;
    }
    // set_parameter 同步触发 onParamChange（同一个执行器线程，无需加锁），
    // 校验失败时 successful=false、reason 带原因。
    // 参数若被 yaml 整数字面量声明成 INTEGER（如 max_area: 130），rclcpp 会拒绝 DOUBLE 类型的
    // 新值（类型不匹配）；这里把值的类型对齐到已声明的类型，让调参仍可用
    ParamValue coerced = v;
    const auto declared = this->get_parameter(name).get_type();
    if (declared == rclcpp::ParameterType::PARAMETER_INTEGER && coerced.type == ParamValue::Type::kDouble) {
      coerced.type = ParamValue::Type::kInt;
      coerced.i = static_cast<long long>(std::llround(coerced.d));
    } else if (declared == rclcpp::ParameterType::PARAMETER_DOUBLE && coerced.type == ParamValue::Type::kInt) {
      coerced.type = ParamValue::Type::kDouble;
      coerced.d = static_cast<double>(coerced.i);
    }
    const auto result = this->set_parameter(parameterFromValue(name, coerced));
    if (!result.successful) {
      *err = result.reason.empty() ? "节点拒绝了该值" : result.reason;
      return false;
    }
    return true;
  }

  // ---- 跨节点：hik_camera 参数（全异步 + 缓存，V-01）----
  //
  // 以前在执行器线程里 wait_for(500ms) 等服务响应：响应必须由同一个执行器线程从 DDS 取回，
  // 而它正被 wait_for 占着 → 必然超时，LIST 还要卡 1 秒。现在：
  //   GET  → 读 cam_cache_（1Hz 异步刷新），未命中返回 false，零阻塞
  //   SET  → async_send_request 后置 remote_pending_，回调里补答应答

  // 1Hz：拉一次相机参数进缓存；顺便给卡死的 SET 兜底超时
  void camSyncTick() {
    const auto now = std::chrono::steady_clock::now();
    if (remote_pending_.load()) {
      const auto waited = std::chrono::duration_cast<std::chrono::milliseconds>(
                              now - remote_sent_at_).count();
      if (waited > 1500) {
        remote_pending_.store(false);
        tuner_.pushReply("{\"ok\":false,\"name\":\"" + yq_dart_aim::jsonEscape(remote_pending_name_) +
                         "\",\"error\":\"相机节点(" + camera_node_ + ")响应超时\"}");
        remote_pending_name_.clear();
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "相机参数 SET 超时（%.1fs），已放弃等待", waited / 1000.0);
      }
      return;  // 有在途请求时不发新的
    }
    if (!cam_get_client_ || !cam_get_client_->service_is_ready()) {
      if (!cam_cache_.empty()) {
        cam_cache_.clear();
        RCLCPP_DEBUG(this->get_logger(), "相机参数服务不可达，缓存已清空");
      }
      return;
    }
    auto req = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
    for (const auto& meta : yq_dart_aim::paramRegistry()) {
      if (meta.owner == yq_dart_aim::ParamOwner::kHikCamera) req->names.push_back(meta.name);
    }
    if (req->names.empty()) return;
    cam_get_client_->async_send_request(
        req, [this, names = req->names](rclcpp::Client<
                                           rcl_interfaces::srv::GetParameters>::SharedFuture fut) {
          auto resp = fut.get();
          if (!resp) return;
          for (size_t i = 0; i < resp->values.size() && i < names.size(); ++i) {
            ParamValue v;
            switch (resp->values[i].type) {
              case rclcpp::ParameterType::PARAMETER_INTEGER:
                v.type = ParamValue::Type::kInt;
                v.i = resp->values[i].integer_value;
                break;
              case rclcpp::ParameterType::PARAMETER_DOUBLE:
                v.type = ParamValue::Type::kDouble;
                v.d = resp->values[i].double_value;
                break;
              case rclcpp::ParameterType::PARAMETER_BOOL:
                v.type = ParamValue::Type::kBool;
                v.b = resp->values[i].bool_value;
                break;
              case rclcpp::ParameterType::PARAMETER_STRING:
                v.type = ParamValue::Type::kString;
                v.s = resp->values[i].string_value;
                break;
              default:
                continue;
            }
            cam_cache_[names[i]] = v;
          }
          // 相机参数第一次拉到时补打一遍（启动日志里 logEffectiveParameters 时相机还没同步）
          if (!cam_cache_.empty() && !cam_cache_logged_) {
            cam_cache_logged_ = true;
            RCLCPP_INFO(this->get_logger(), "---- 相机参数(hik_camera) ----");
            for (const auto& meta : yq_dart_aim::paramRegistry()) {
              if (meta.owner != yq_dart_aim::ParamOwner::kHikCamera) continue;
              const auto it = cam_cache_.find(meta.name);
              if (it != cam_cache_.end()) {
                RCLCPP_INFO(this->get_logger(), "  %s = %s  (%s)", meta.name,
                            it->second.toJson().c_str(), meta.label);
              }
            }
          }
        });
  }

  bool camCacheGet(const std::string& name, ParamType type, ParamValue* out) const {
    const auto it = cam_cache_.find(name);
    if (it == cam_cache_.end()) return false;  // 相机不可达：LIST/GET 里不出现，不卡任何人
    *out = it->second;
    // 以注册表类型为准（相机节点把 double 声明成 int 时做个归一）
    if (type == ParamType::kDouble && out->type == ParamValue::Type::kInt) {
      out->type = ParamValue::Type::kDouble;
      out->d = static_cast<double>(out->i);
    }
    return true;
  }

  bool remoteSet(const std::string& name, const ParamValue& v, ParamType /*type*/, std::string* err,
                 bool* deferred) {
    if (!cam_set_client_ || !cam_set_client_->service_is_ready()) {
      *err = "相机节点(" + camera_node_ + ")不可达";
      return false;
    }
    if (remote_pending_.load()) {
      *err = "上一条相机参数尚未返回，请稍后再试";
      return false;
    }
    auto req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
    rcl_interfaces::msg::Parameter param;
    param.name = name;
    param.value = parameterValueFrom(v);
    req->parameters.push_back(param);

    remote_sent_at_ = std::chrono::steady_clock::now();
    remote_pending_name_ = name;  // 超时应答里要带上 name，PC 端才能按 id 对上
    remote_pending_.store(true);
    *deferred = true;

    const std::string value_json = v.toJson();
    cam_set_client_->async_send_request(
        req, [this, name, value_json](rclcpp::Client<
                                          rcl_interfaces::srv::SetParameters>::SharedFuture fut) {
          std::string reply;
          auto resp = fut.get();
          // 三种应答都带 "name"，ParamTuner::pushReply 靠它找回请求 id（PC 端按 id 关联应答）
          const std::string name_field = "\"name\":\"" + yq_dart_aim::jsonEscape(name) + "\"";
          if (!resp || resp->results.empty()) {
            reply = "{\"ok\":false," + name_field + ",\"error\":\"相机节点无响应\"}";
          } else if (!resp->results[0].successful) {
            reply = "{\"ok\":false," + name_field + ",\"error\":\"" +
                    yq_dart_aim::jsonEscape(resp->results[0].reason.empty()
                                                ? std::string("相机节点拒绝了该值")
                                                : resp->results[0].reason) +
                    "\"}";
          } else {
            reply = "{\"ok\":true," + name_field + ",\"value\":" + value_json +
                    ",\"node\":\"" + camera_node_ + "\"}";
          }
          remote_pending_.store(false);
          tuner_.pushReply(reply);
          remote_pending_name_.clear();
        });
    return true;
  }

  // ---- STATUS：给调参界面看的运行状态 ----
  std::map<std::string, std::string> tunerStatus() {
    std::map<std::string, std::string> m;
    const bool model_active = use_model_.load() && model_detector_.isReady();
    m["mode"] = currentModeName();
    // HSV 模式（含 X5 纯 HSV 构建）没有加载模型：backend/target_class 显示“未使用”，
    // 避免把 infer_backend_ 的初值/模型默认目标误报成正在用的后端和类别
    m["backend"] = model_active ? std::string(yq_dart_aim::backendName(infer_backend_))
                                : std::string("未使用(HSV)");
    m["target_class"] = model_active ? className(currentWantClass()) : std::string("-");
    m["serial_connected"] = getMcuStatus().valid ? "yes" : "no";
    m["serial_port_open"] = serial_manager_.isEnabled() && serial_manager_.isConnected() ? "yes" : "no";
    m["infer_fails"] = std::to_string(model_detector_.inferFailStreak());
    m["last_detection_ms"] = std::to_string(
        static_cast<long long>(model_detector_.resultAgeMs()));
    m["fps"] = std::to_string(static_cast<long long>(measured_fps_));
    std::lock_guard<std::mutex> lock(status_mutex_);
    char buf[32];
    snprintf(buf, sizeof(buf), "%.1f", status_err_x_);
    m["aim_err_x_px"] = buf;
    m["aiming"] = status_aiming_ ? "yes" : "no";
    return m;
  }

  // ---- SAVE：把当前值写进运行时覆盖层（V-02/V-19）----
  // 写 $DART_CONFIG_DIR/params_runtime.yaml（本节点）与 camera_params_runtime.yaml（相机节点）。
  // 任何一项读不到/写失败都在返回里逐项报出来，不再静默跳过。
  bool tunerSave(std::string* err) {
    std::vector<std::pair<std::string, YamlValue>> dart_items;
    std::vector<std::pair<std::string, YamlValue>> cam_items;
    std::vector<std::string> failed;
    for (const auto& meta : yq_dart_aim::paramRegistry()) {
      ParamValue v;
      if (!tunerGet(meta.name, &v)) {
        if (meta.owner == yq_dart_aim::ParamOwner::kHikCamera) {
          failed.push_back(std::string(meta.name) + ": 相机节点不可达，未保存");
        } else {
          failed.push_back(std::string(meta.name) + ": 读取失败，未保存");
        }
        continue;
      }
      const YamlValue yv = yamlFromValue(meta.type, v);
      if (meta.owner == yq_dart_aim::ParamOwner::kHikCamera) {
        cam_items.emplace_back(meta.name, yv);
      } else {
        dart_items.emplace_back(meta.name, yv);
      }
    }

    const std::vector<std::string> header = {
        "yq_dart_aim 运行时参数覆盖层 —— 由串口/网络调参 SAVE 自动生成，请勿手改格式",
        "加载顺序：params.yaml(包内默认) -> profiles/<platform>.yaml -> 本文件（后者覆盖前者）",
        "删除本文件即可恢复打包默认值；相机参数见同目录 camera_params_runtime.yaml",
    };
    std::string e1;
    const bool dart_written =
        yq_dart_aim::writeYamlFile(runtimeYamlPath(), this->get_name(), header, dart_items, &e1);
    if (!dart_written) {
      failed.push_back("params_runtime.yaml: " + e1);
    }
    if (!cam_items.empty()) {
      const std::vector<std::string> cam_header = {
          "hik_camera 运行时参数覆盖层 —— 由 dart_aim_node 调参 SAVE 自动生成",
          "由 hik_camera.launch.py 叠加在 camera_params.yaml 之后；删除即可恢复默认值",
      };
      std::string e2;
      if (!yq_dart_aim::writeYamlFile(cameraRuntimeYamlPath(), camera_node_, cam_header, cam_items,
                                      &e2)) {
        failed.push_back("camera_params_runtime.yaml: " + e2);
      }
    }

    if (!failed.empty()) {
      std::string joined = dart_written ? "本节点参数已写入 params_runtime.yaml；未保存项: "
                                        : "保存失败: ";
      for (size_t i = 0; i < failed.size(); ++i) {
        if (i > 0) joined += "; ";
        joined += failed[i];
      }
      *err = joined;
      RCLCPP_ERROR(this->get_logger(), "调参 SAVE 部分失败: %s", joined.c_str());
      return false;
    }
    RCLCPP_INFO(this->get_logger(), "调参 SAVE: 已写回 %zu 项到 %s, %zu 项到 %s",
                dart_items.size(), runtimeYamlPath().c_str(), cam_items.size(),
                cameraRuntimeYamlPath().c_str());
    return true;
  }

  // ---- 预设 ----
  std::vector<std::string> listPresets() {
    std::vector<std::string> out;
    std::set<std::string> seen;
    for (const auto& dir : presetDirs()) {
      std::error_code ec;
      if (!std::filesystem::is_directory(dir, ec)) continue;
      for (const auto& entry : std::filesystem::directory_iterator(dir, ec)) {
        if (ec) break;
        if (entry.path().extension() != ".yaml") continue;
        const std::string stem = entry.path().stem().string();
        if (seen.insert(stem).second) out.push_back(stem);  // 用户目录优先，同名不重复
      }
    }
    std::sort(out.begin(), out.end());
    return out;
  }

  // 加载预设（V-20）：用 ParamValue::fromString 统一解析，非法/越界逐项统计并回报
  bool loadPreset(const std::string& name, std::string* err) {
    if (name.empty() || name.find('/') != std::string::npos || name.find("..") != std::string::npos ||
        name.find('\\') != std::string::npos) {
      *err = "预设名非法: " + name;
      return false;
    }
    std::filesystem::path path;
    for (const auto& dir : presetDirs()) {
      const std::filesystem::path candidate = dir / (name + ".yaml");
      if (std::filesystem::exists(candidate)) {
        path = candidate;
        break;
      }
    }
    if (path.empty()) {
      *err = "预设不存在: " + name;
      return false;
    }
    std::ifstream f(path);
    if (!f.good()) {
      *err = "预设打不开: " + path.string();
      return false;
    }

    int applied = 0;
    std::vector<std::string> skipped;
    std::string line;
    while (std::getline(f, line)) {
      const std::string t = trimStr(line);
      if (t.empty() || t[0] == '#' || t[0] == '_') continue;  // 注释与 _label/_desc/_time 元数据
      const size_t colon = t.find(':');
      if (colon == std::string::npos) continue;
      const std::string key = trimStr(t.substr(0, colon));
      const std::string val = trimStr(t.substr(colon + 1));
      if (val.empty()) continue;
      const ParamMeta* meta = yq_dart_aim::findParam(key);
      if (meta == nullptr) {
        skipped.push_back(key + "(未知参数)");
        continue;
      }
      if (!meta->tunable) {
        skipped.push_back(key + "(不支持运行期修改)");
        continue;
      }
      if (meta->owner == yq_dart_aim::ParamOwner::kHikCamera) {
        skipped.push_back(key + "(相机参数请单独 SET)");
        continue;
      }
      bool ok = false;
      const ParamValue v = ParamValue::fromString(val, valueTypeOf(meta->type), &ok);
      if (!ok) {
        skipped.push_back(key + "(值格式不对: " + val + ")");
        continue;
      }
      std::string e;
      bool deferred = false;
      if (tunerSet(key, v, &e, &deferred)) {
        ++applied;
      } else {
        skipped.push_back(key + "(" + (e.empty() ? "被拒绝" : e) + ")");
      }
    }

    std::string summary = "预设 " + name + ": 已应用 " + std::to_string(applied) + " 项";
    if (!skipped.empty()) {
      summary += "，跳过 " + std::to_string(skipped.size()) + " 项: ";
      for (size_t i = 0; i < skipped.size(); ++i) {
        if (i > 0) summary += ", ";
        summary += skipped[i];
      }
      RCLCPP_WARN(this->get_logger(), "调参 %s（注意尚未落盘，需 SAVE）", summary.c_str());
    } else {
      RCLCPP_INFO(this->get_logger(), "调参 %s（注意尚未落盘，需 SAVE）", summary.c_str());
    }
    *err = summary;  // cmdLoad 只在返回 false 时用 err；这里留给日志
    return true;
  }

private:
  // ==================== 路径 ====================
  static std::string shareDir() {
    try {
      return ament_index_cpp::get_package_share_directory("yq_dart_aim");
    } catch (const std::exception&) {
      return ".";
    }
  }

  // 配置目录：$DART_CONFIG_DIR 优先；没设则退化为 <包 share>/config
  // （退化时 SAVE 仍能成功，但下次 colcon build 会被覆盖 —— 启动日志会提示）
  static std::string configDir() {
    const char* env = std::getenv("DART_CONFIG_DIR");
    if (env != nullptr && env[0] != '\0') return env;
    return (std::filesystem::path(shareDir()) / "config").string();
  }

  static std::string runtimeYamlPath() {
    return (std::filesystem::path(configDir()) / "params_runtime.yaml").string();
  }
  static std::string cameraRuntimeYamlPath() {
    return (std::filesystem::path(configDir()) / "camera_params_runtime.yaml").string();
  }

  static std::vector<std::filesystem::path> presetDirs() {
    return {std::filesystem::path(configDir()) / "presets",
            std::filesystem::path(shareDir()) / "presets"};
  }

  // tune_port 的"设备路径"：tcp:8766 / :8766 不是设备，返回空串以便 sameDevicePath 直接判否
  std::string tunePortDevice() const {
    const std::string port = getString("tune_port");
    const size_t colon = port.find(':');
    if (colon != std::string::npos) {
      const std::string head = port.substr(0, colon);
      if (head == "tcp" || head.empty()) return "";
    }
    return port;
  }

  // 相对模型路径统一按 <包 share>/model/ 解析：
  //   params.yaml 里直接写 praysky_coord_576x768_cut.onnx 即可，
  //   RDK X5 与 x86 共用一套配置，不再写死绝对路径。
  static std::string resolveModelPath(const std::string& path) {
    if (path.empty() || path.front() == '/') {
      return path;
    }
    return (std::filesystem::path(shareDir()) / "model" / path).string();
  }

  // ==================== 参数声明（注册表驱动）====================
  void declareParameters() {
    // 自动声明（NodeOptions）已经把 yaml 里出现的键声明成参数了；
    // 这里只补 yaml 没给的键，用注册表的 def 兜底（def 与 params.yaml 保持一致）
    for (const auto& meta : yq_dart_aim::paramRegistry()) {
      if (this->has_parameter(meta.name)) continue;
      this->declare_parameter(meta.name,
                              parameterFromText(meta.name, meta.type, meta.def ? meta.def : "")
                                  .get_parameter_value());
    }
    // 偏移查找表
    for (int t = 0; t < 3; ++t) {
      for (int d = 0; d < 4; ++d) {
        const std::string name = "offset_" + std::to_string(t) + "_" + std::to_string(d);
        offset_lookup_[static_cast<size_t>(t)][static_cast<size_t>(d)] = getDouble(name);
      }
    }
  }

  // ---- 容错的参数读取：yaml 里把 double 写成整数字面量（max_area: 130）时
  //      参数会被声明成 INTEGER，直接 as_double() 会抛 ParameterTypeException ----
  int64_t getInt(const std::string& name) const {
    const rclcpp::Parameter p = this->get_parameter(name);
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) return paramAsInt(p);
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      return static_cast<int64_t>(std::llround(paramAsDouble(p)));
    }
    RCLCPP_ERROR(this->get_logger(), "参数 %s 类型不是数值，按 0 处理", name.c_str());
    return 0;
  }
  double getDouble(const std::string& name) const {
    const rclcpp::Parameter p = this->get_parameter(name);
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) return paramAsDouble(p);
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      return static_cast<double>(paramAsInt(p));
    }
    RCLCPP_ERROR(this->get_logger(), "参数 %s 类型不是数值，按 0.0 处理", name.c_str());
    return 0.0;
  }
  bool getBool(const std::string& name) const {
    const rclcpp::Parameter p = this->get_parameter(name);
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) return p.as_bool();
    RCLCPP_ERROR(this->get_logger(), "参数 %s 类型不是 bool，按 false 处理", name.c_str());
    return false;
  }
  std::string getString(const std::string& name) const {
    const rclcpp::Parameter p = this->get_parameter(name);
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_STRING) return p.as_string();
    RCLCPP_ERROR(this->get_logger(), "参数 %s 类型不是 string，按空串处理", name.c_str());
    return "";
  }

  // V-38：yaml 里写错名字的键不再静默失效，启动时点名
  void auditDeclaredParameters() {
    std::set<std::string> known;
    for (const auto& meta : yq_dart_aim::paramRegistry()) known.insert(meta.name);
    known.insert("use_sim_time");
    for (const auto& name : this->list_parameters({}, 0).names) {
      if (known.count(name) == 0) {
        RCLCPP_WARN(this->get_logger(),
                    "参数 '%s' 不在注册表里（yaml 键名拼错？），本节点不会使用它", name.c_str());
      }
    }
    // 注册表要求 double、yaml 却给了整数字面量：能工作（getInt/getDouble 容错），
    // 但 ros2 param set / 调参 SET 会因类型不匹配被 rclcpp 拒绝，提示改成 x.0
    for (const auto& meta : yq_dart_aim::paramRegistry()) {
      if (!this->has_parameter(meta.name)) continue;
      const auto t = this->get_parameter(meta.name).get_type();
      if (meta.type == ParamType::kDouble && t == rclcpp::ParameterType::PARAMETER_INTEGER) {
        RCLCPP_WARN(this->get_logger(),
                    "参数 '%s' 应为 double，yaml 里请写成带小数点的字面量（如 130.0）", meta.name);
      }
    }
  }

  // V-37：启动时把全部生效参数打一遍，赛后复盘有据可查
  void logEffectiveParameters() {
    RCLCPP_INFO(this->get_logger(), "---- 生效参数 ----");
    for (const auto& meta : yq_dart_aim::paramRegistry()) {
      ParamValue v;
      if (!tunerGet(meta.name, &v)) continue;
      RCLCPP_INFO(this->get_logger(), "  %s = %s  (%s)", meta.name, v.toJson().c_str(), meta.label);
    }
  }

  // ==================== 模型参数 ====================
  yq_dart_aim::ModelParams buildModelParams() const {
    yq_dart_aim::ModelParams p;
    p.backend = infer_backend_;
    // 分后端的模型路径：model_path_{cpu,bpu} 为空时回退到通用 model_path
    const std::string cpu_path = getString("model_path_cpu");
    const std::string bpu_path = getString("model_path_bpu");
    const std::string common_path = getString("model_path");
    switch (p.backend) {
      case yq_dart_aim::InferBackend::kBpu:
        p.model_path = bpu_path.empty() ? common_path : bpu_path;
        break;
      default:
        p.model_path = cpu_path.empty() ? common_path : cpu_path;
        break;
    }
    p.model_path = resolveModelPath(p.model_path);
    p.conf_threshold = static_cast<float>(getDouble("conf_threshold"));
    p.nms_threshold = static_cast<float>(getDouble("model_nms_threshold"));
    p.input_width = static_cast<int>(getInt("model_input_width"));
    p.input_height = static_cast<int>(getInt("model_input_height"));
    p.max_result_age_ms = effectiveMaxResultAgeMs(static_cast<int>(getInt("model_result_max_age_ms")));
    p.intraop_threads = static_cast<int>(getInt("ort_threads"));
    return p;
  }

  // V-03：model_result_max_age_ms=0 表示"自动"——BPU 默认 250ms 防卡死，其它后端不限制
  int effectiveMaxResultAgeMs(int configured) const {
    if (configured > 0) return configured;
    return infer_backend_ == yq_dart_aim::InferBackend::kBpu ? yq_dart_aim::MODEL_AUTO_MAX_AGE_BPU_MS
                                                             : 0;
  }

  // 尝试进入模型模式。任何一步失败都明确报错并返回 false（由调用方退回 HSV）。
  bool tryEnableModel() {
    if (model_detector_.isReady()) {
      return true;  // 已经加载过
    }
    if (!this->has_parameter("infer_backend")) return false;
    const std::string backend_text = getString("infer_backend");
    if (!yq_dart_aim::parseInferBackendOrAuto(backend_text, infer_backend_)) {
      RCLCPP_ERROR(this->get_logger(),
                   "infer_backend='%s' 无法识别或没有可用后端（可用: auto / CPU / BPU / OpenVINO / DNN）",
                   backend_text.c_str());
      return false;
    }
    const yq_dart_aim::ModelParams mp = buildModelParams();
    if (mp.model_path.empty()) {
      RCLCPP_ERROR(this->get_logger(),
                   "use_model=true 但 %s 后端没有模型路径，已退回 HSV 模式"
                   "（CPU/OpenVINO 填 model_path_cpu 指向切好的 .onnx；BPU 填 model_path_bpu 指向量化 .bin）",
                   yq_dart_aim::backendName(mp.backend));
      return false;
    }
    if (mp.max_result_age_ms > 0 && getInt("model_result_max_age_ms") == 0) {
      RCLCPP_INFO(this->get_logger(),
                  "model_result_max_age_ms=0 -> 后端 %s 自动取 %d ms（推理卡死/失败时不再沿用旧结果）",
                  yq_dart_aim::backendName(mp.backend), mp.max_result_age_ms);
    }
    if (!model_detector_.loadModel(mp)) {
      RCLCPP_ERROR(this->get_logger(),
                   "模型加载失败: 后端=%s 路径=%s，已退回 HSV 模式"
                   "（检查文件是否存在、格式是否与 infer_backend 匹配）",
                   yq_dart_aim::backendName(mp.backend), mp.model_path.c_str());
      return false;
    }
    RCLCPP_INFO(this->get_logger(), "模型模式已启用: 后端=%s 路径=%s (输入 %dx%d, 线程 %d)",
                yq_dart_aim::backendName(mp.backend), mp.model_path.c_str(),
                mp.input_width, mp.input_height, mp.intraop_threads);
    return true;
  }

  // ==================== 缓存参数更新 ====================
  void updateCachedParams() {
    // 图像处理参数
    image_params_.crop_width = static_cast<int>(getInt("crop_width"));
    image_params_.crop_height = static_cast<int>(getInt("crop_height"));
    image_params_.h_min = static_cast<int>(getInt("h_min"));
    image_params_.s_min = static_cast<int>(getInt("s_min"));
    image_params_.v_min = static_cast<int>(getInt("v_min"));
    image_params_.h_max = static_cast<int>(getInt("h_max"));
    image_params_.s_max = static_cast<int>(getInt("s_max"));
    image_params_.v_max = static_cast<int>(getInt("v_max"));
    image_params_.morph_kernel_size = static_cast<int>(getInt("morph_kernel_size"));
    image_params_.morph_dilate_kernel_size = static_cast<int>(getInt("morph_dilate_kernel_size"));

    // 目标检测参数
    detect_params_.min_area = getDouble("min_area");
    detect_params_.max_area = getDouble("max_area");

    // 坐标计算参数
    calc_params_.p_err = getDouble("p_err");
    calc_params_.offset_y = getDouble("offset_y");

    // 调试选项
    publish_debug_image_.store(getBool("publish_debug_image"));
    publish_compressed_mask_.store(getBool("publish_compressed_mask"));
    debug_max_fps_ = std::max(1, static_cast<int>(getInt("debug_max_fps")));
    last_debug_time_ = 0.0;
    model_default_target_ = clampTargetId(static_cast<int>(getInt("model_default_target")));
    // 带原子量缓存的参数启动时也必须从参数值初始化：只在 onParamChange 里更新的话，
    // yaml / launch 传入的初值（如 unified.launch 的 hsv_fallback=True）不会生效。
    hsv_fallback_.store(getBool("hsv_fallback"));
    debug_force_hint_.store(std::clamp(static_cast<int>(getInt("debug_force_hint")), -1, 2));
  }

  static int clampTargetId(int v) {
    return std::max(0, std::min(yq_dart_aim::MAX_TARGET_ID, v));
  }

  // 模型结构参数改动后热重载。
  // 注意：on_set_parameters 回调执行期间 get_parameter() 读到的还是旧值
  // （新值要等回调返回后才提交），所以真正的重载交给一个 50ms 的一次性定时器，
  // 由执行器在回调结束之后触发。
  void scheduleModelReload(const char* what) {
    model_reload_reason_ = what;
    if (!model_reload_timer_) {
      model_reload_timer_ = this->create_wall_timer(std::chrono::milliseconds(50), [this]() {
        if (model_reload_timer_) model_reload_timer_->cancel();
        const std::string reason = model_reload_reason_;
        model_reload_reason_.clear();
        reloadModelIfActive(reason.c_str());
      });
    } else {
      model_reload_timer_->reset();
    }
  }

  const char* currentModeName() const {
    return (use_model_.load() && model_detector_.isReady()) ? "model" : "hsv";
  }

  // 一帧 MCU 状态的统一视图。use_serial=true 直接读旧串口路径；
  // use_serial=false 读融合节点转发的 McuState。调用方只认 valid，
  // 不再各自判断数据到底来自串口还是话题。
  struct McuStatus {
    int target = 0;
    int dart_id = 0;
    float encoder_angle = 0.0f;
    bool valid = false;
  };

  McuStatus getMcuStatus() {
    McuStatus status;
    if (use_serial_.load()) {
      // 旧单机路径：保持原有的"先取最新值，再用 hasValidData 判新鲜度"语义
      serial_manager_.getReceivedData(status.target, status.dart_id, status.encoder_angle);
      status.valid = serial_manager_.hasValidData();
      return status;
    }

    // 融合路径：McuState.fresh 由发布端按 SERIAL_STALE_MS 判定；
    // 本地再用同一个 500ms 窗兜底，防止发布端停更后一直沿用旧提示。
    status.target = current_target_;
    status.dart_id = current_dart_id_;
    status.encoder_angle = rx_angle_;
    if (!mcu_state_fresh_ ||
        mcu_state_last_valid_.time_since_epoch().count() == 0) {
      return status;
    }
    const auto age_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                            std::chrono::steady_clock::now() - mcu_state_last_valid_)
                            .count();
    status.valid = age_ms < yq_dart_aim::SERIAL_STALE_MS;
    return status;
  }

  void onMcuState(const yq_dart_aim::msg::McuState::SharedPtr msg) {
    // McuState 与图像回调同在单线程执行器里，不需要加锁。
    current_target_ = clampTargetId(static_cast<int>(msg->enemy));
    current_dart_id_ =
        std::max(0, std::min(yq_dart_aim::MAX_DART_ID, static_cast<int>(msg->dart_id)));
    rx_angle_ = msg->encoder_angle;
    mcu_state_fresh_ = msg->fresh;
    if (msg->fresh) {
      // 与 SerialManager 一致：按本地收到校验通过数据的时刻计时，不用 header.stamp。
      mcu_state_last_valid_ = std::chrono::steady_clock::now();
    }
  }

  // 当前"要打"的模型类别 id（-1 = 不瞄准）。给 STATUS 用。
  int currentWantClass() {
    const McuStatus mcu = getMcuStatus();
    return yq_dart_aim::ModelDetector::classIdForTarget(
        mcu.valid ? current_target_ : model_default_target_);
  }

  static std::string className(int class_id) {
    if (class_id < 0 || class_id >= yq_dart_aim::model_classes::kNumClasses) return "none";
    return yq_dart_aim::model_classes::kNames[class_id];
  }

  // 画一个带黑底的标签，保证在任何背景上都读得清
  static void drawLabel(cv::Mat& img, const std::string& text, cv::Point org, cv::Scalar color) {
    int baseline = 0;
    const double scale = 0.6;
    const int thickness = 2;
    cv::Size sz = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, scale, thickness, &baseline);
    const int x = std::max(0, std::min(org.x, img.cols - sz.width - 6));
    const int y = std::max(sz.height + 4, std::min(org.y, img.rows - 4));
    cv::rectangle(img, cv::Rect(x - 3, y - sz.height - 4, sz.width + 6, sz.height + 7),
                  cv::Scalar(0, 0, 0), cv::FILLED);
    cv::putText(img, text, cv::Point(x, y), cv::FONT_HERSHEY_SIMPLEX, scale, color, thickness,
                cv::LINE_AA);
  }

  // 模型原生检测结果可视化：框和标签都直接来自模型输出
  // （box = 模型给的 xyxy，label = 模型的类别名 + 置信度），不做任何再加工
  void drawModelDetections(cv::Mat& vis,
                           const std::vector<yq_dart_aim::TargetInfo>& detections) const {
    for (const auto& t : detections) {
      const cv::Scalar color(0, 255, 0);
      cv::rectangle(vis, t.bbox, color, 2);
      cv::circle(vis, t.center, 3, cv::Scalar(0, 0, 255), -1);
      char label[64];
      snprintf(label, sizeof(label), "%s %.0f%%", className(t.class_id).c_str(),
               t.confidence * 100.0f);
      drawLabel(vis, label, cv::Point(t.bbox.x, t.bbox.y - 5), color);
    }
  }

  void reloadModelIfActive(const char* what) {
    if (!use_model_.load()) {
      RCLCPP_INFO(this->get_logger(), "%s 已更新（当前非模型模式，未重载）", what);
      return;
    }
    model_detector_.unloadModel();
    sg_filter_x_.reset();
    last_result_seq_ = 0;
    tryEnableModel();
    RCLCPP_INFO(this->get_logger(), "模型重载(%s)结果: %s", what, currentModeName());
  }

  // ==================== 参数变更回调（V-21：范围 + 组合校验）====================
  rcl_interfaces::msg::SetParametersResult onParamChange(
      const std::vector<rclcpp::Parameter>& params) {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    // ---- 1) 逐项校验（注册表范围 / 奇数核 / 波特率 / 后端名）----
    for (const auto& p : params) {
      const ParamMeta* meta = yq_dart_aim::findParam(p.get_name());
      if (meta == nullptr) continue;  // use_sim_time 等系统参数
      std::string reason;
      if (!validateParam(*meta, p, &reason)) {
        result.successful = false;
        result.reason = reason;
        RCLCPP_WARN(this->get_logger(), "拒绝参数 %s: %s", p.get_name().c_str(), reason.c_str());
        return result;
      }
    }

    // ---- 2) 组合校验（用"本次全部生效后"的值）----
    // 注意：on_set_parameters 回调执行期间 get_parameter() 读到的还是旧值，
    // 所以"生效后的值"必须优先从 params 向量里取
    auto effectiveInt = [&](const char* name) -> int64_t {
      for (const auto& p : params) {
        if (p.get_name() == name) {
          if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) return paramAsInt(p);
          return static_cast<int64_t>(std::llround(paramAsDouble(p)));
        }
      }
      return getInt(name);
    };
    auto effectiveDouble = [&](const char* name) -> double {
      for (const auto& p : params) {
        if (p.get_name() == name) {
          if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) return paramAsDouble(p);
          return static_cast<double>(paramAsInt(p));
        }
      }
      return getDouble(name);
    };
    auto effectiveStr = [&](const char* name) -> std::string {
      for (const auto& p : params) {
        if (p.get_name() == name) return p.as_string();
      }
      return getString(name);
    };
    // 注：h_min > h_max 现在是合法的"红色回绕"写法（见 ImageProcessor::thresholdHsv），不校验
    if (effectiveInt("s_min") > effectiveInt("s_max")) {
      return rejected("s_min 不能大于 s_max");
    }
    if (effectiveInt("v_min") > effectiveInt("v_max")) {
      return rejected("v_min 不能大于 v_max");
    }
    if (effectiveDouble("min_area") > effectiveDouble("max_area")) {
      return rejected("min_area 不能大于 max_area");
    }
    // crop 不能超过相机图幅（只在已经收到过图像时才能校验；没收到就先放过，运行时 cropCenter 会截断）
    if (last_frame_size_.width > 0) {
      const int64_t cw = effectiveInt("crop_width");
      const int64_t ch = effectiveInt("crop_height");
      if (cw > last_frame_size_.width || ch > last_frame_size_.height) {
        return rejected("crop_" + std::string(cw > last_frame_size_.width ? "width" : "height") +
                        " 超过图像尺寸 " + std::to_string(last_frame_size_.width) + "x" +
                        std::to_string(last_frame_size_.height));
      }
    }
    if (effectiveStr("image_topic").empty() && effectiveStr("image_topic_compressed").empty()) {
      return rejected("image_topic 与 image_topic_compressed 不能同时为空");
    }
    {
      const std::string tune = effectiveStr("tune_port");
      const std::string mcu = effectiveStr("usart_port");
      std::string tune_dev = tune;
      const size_t colon = tune.find(':');
      if (colon != std::string::npos && (tune.substr(0, colon) == "tcp" || colon == 0)) {
        tune_dev.clear();
      }
      if (!tune_dev.empty() && !mcu.empty() && yq_dart_aim::sameDevicePath(tune_dev, mcu)) {
        return rejected("tune_port 与 usart_port 不能是同一个设备");
      }
    }

    // ---- 3) 应用 ----
    for (const auto& p : params) {
      applyParam(p, params);
    }
    return result;
  }

  rcl_interfaces::msg::SetParametersResult rejected(const std::string& reason) const {
    rcl_interfaces::msg::SetParametersResult r;
    r.successful = false;
    r.reason = reason;
    RCLCPP_WARN(this->get_logger(), "拒绝参数变更: %s", reason.c_str());
    return r;
  }

  bool validateParam(const ParamMeta& meta, const rclcpp::Parameter& p, std::string* reason) const {
    const auto t = p.get_type();
    switch (meta.type) {
      case ParamType::kInt:
      case ParamType::kDouble: {
        double num = 0.0;
        if (t == rclcpp::ParameterType::PARAMETER_INTEGER) {
          num = static_cast<double>(paramAsInt(p));
        } else if (t == rclcpp::ParameterType::PARAMETER_DOUBLE) {
          num = paramAsDouble(p);
        } else {
          *reason = meta.name + std::string(" 应为数值");
          return false;
        }
        if (!yq_dart_aim::paramInRange(meta, num)) {
          char buf[160];
          snprintf(buf, sizeof(buf), "%s 超出范围: 允许 %g ~ %g，当前 %g", meta.name, meta.min,
                   meta.max, num);
          *reason = buf;
          return false;
        }
        if (std::string(meta.name).rfind("morph_", 0) == 0 &&
            std::llround(num) % 2 == 0) {
          *reason = meta.name + std::string(" 必须是奇数（不再静默 ±1）");
          return false;
        }
        if (std::string(meta.name) == "bound_rate" &&
            yq_dart_aim::baudToConstant(static_cast<int>(std::llround(num))) == 0) {
          *reason = "bound_rate 不是支持的波特率（9600/19200/38400/57600/115200/230400/460800/921600）";
          return false;
        }
        return true;
      }
      case ParamType::kBool:
        if (t != rclcpp::ParameterType::PARAMETER_BOOL) {
          *reason = meta.name + std::string(" 应为 bool");
          return false;
        }
        return true;
      case ParamType::kString: {
        if (t != rclcpp::ParameterType::PARAMETER_STRING) {
          *reason = meta.name + std::string(" 应为 string");
          return false;
        }
        if (std::string(meta.name) == "infer_backend") {
          yq_dart_aim::InferBackend parsed{};
          if (!yq_dart_aim::parseInferBackendOrAuto(p.as_string(), parsed)) {
            *reason = "infer_backend 只能是 auto / CPU / BPU / OpenVINO / DNN";
            return false;
          }
        }
        return true;
      }
    }
    return true;
  }

  // 应用单个参数。all 是本次批量设置的全部参数：回调期间新值尚未提交，
  // 需要读到"同批其它参数新值"的地方（串口重配、阈值、图像话题）要从 all 里取。
  void applyParam(const rclcpp::Parameter& p, const std::vector<rclcpp::Parameter>& all) {
    const std::string name = p.get_name();
    auto newInt = [&](const char* n, int64_t fallback) {
      for (const auto& q : all) {
        if (q.get_name() == n) {
          if (q.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) return q.as_int();
          return static_cast<int64_t>(std::llround(q.as_double()));
        }
      }
      return fallback;
    };
    auto newDouble = [&](const char* n, double fallback) {
      for (const auto& q : all) {
        if (q.get_name() == n) {
          if (q.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) return q.as_double();
          return static_cast<double>(q.as_int());
        }
      }
      return fallback;
    };
    auto newStr = [&](const char* n, const std::string& fallback) {
      for (const auto& q : all) {
        if (q.get_name() == n) return q.as_string();
      }
      return fallback;
    };

    if (name == "use_serial") {
      use_serial_.store(p.as_bool());
      serial_manager_.setEnabled(use_serial_.load());
      if (use_serial_.load()) serial_manager_.startMonitoring();
    } else if (name == "bound_rate" || name == "usart_port") {
      // 重新初始化串口：initialize() 会先关掉所有端口，保证新波特率/新端口真正生效（V-05）
      const std::string port = newStr("usart_port", getString("usart_port"));
      const int baud = static_cast<int>(newInt("bound_rate", getInt("bound_rate")));
      serial_manager_.initialize(port, baud);
      if (use_serial_.load()) serial_manager_.startMonitoring();
      RCLCPP_INFO(this->get_logger(), "串口重配: %s @ %d", port.c_str(), baud);
    } else if (name == "serial_rx_timeout_ms") {
      serial_manager_.setRxTimeoutMs(static_cast<int>(paramAsInt(p)));
    } else if (name == "tune_port") {
      RCLCPP_WARN(this->get_logger(), "tune_port 运行期修改需重启节点才生效");
    } else if (name == "image_topic" || name == "image_topic_compressed") {
      // V-06：两个话题参数都触发重订阅（值从 all 里取，见上面的说明）
      createImageSubscription(newStr("image_topic", getString("image_topic")),
                              newStr("image_topic_compressed", getString("image_topic_compressed")));
    } else if (name == "crop_width") {
      image_params_.crop_width = static_cast<int>(paramAsInt(p));
    } else if (name == "crop_height") {
      image_params_.crop_height = static_cast<int>(paramAsInt(p));
    } else if (name == "h_min") {
      image_params_.h_min = static_cast<int>(paramAsInt(p));
    } else if (name == "s_min") {
      image_params_.s_min = static_cast<int>(paramAsInt(p));
    } else if (name == "v_min") {
      image_params_.v_min = static_cast<int>(paramAsInt(p));
    } else if (name == "h_max") {
      image_params_.h_max = static_cast<int>(paramAsInt(p));
    } else if (name == "s_max") {
      image_params_.s_max = static_cast<int>(paramAsInt(p));
    } else if (name == "v_max") {
      image_params_.v_max = static_cast<int>(paramAsInt(p));
    } else if (name == "min_area") {
      detect_params_.min_area = paramAsDouble(p);
    } else if (name == "max_area") {
      detect_params_.max_area = paramAsDouble(p);
    } else if (name == "offset_y") {
      calc_params_.offset_y = paramAsDouble(p);
    } else if (name == "publish_debug_image") {
      publish_debug_image_.store(p.as_bool());
    } else if (name == "debug_max_fps") {
      debug_max_fps_ = std::max(1, static_cast<int>(paramAsInt(p)));
      RCLCPP_INFO(this->get_logger(), "调试图限速: %d fps", debug_max_fps_);
    } else if (name == "publish_compressed_mask") {
      publish_compressed_mask_.store(p.as_bool());
    } else if (name == "enable_record") {
      if (p.as_bool()) {
        setupRecordTopics();
      } else {
        teardownRecordTopics();
      }
    } else if (name == "p_err") {
      calc_params_.p_err = paramAsDouble(p);
      RCLCPP_INFO(this->get_logger(), "p_err updated: %f", calc_params_.p_err);
    } else if (name == "morph_kernel_size") {
      image_params_.morph_kernel_size = static_cast<int>(paramAsInt(p));
    } else if (name == "morph_dilate_kernel_size") {
      image_params_.morph_dilate_kernel_size = static_cast<int>(paramAsInt(p));
    } else if (name == "use_model") {
      use_model_.store(p.as_bool());
      sg_filter_x_.reset();  // 切换模式时重置滤波器
      last_result_seq_ = 0;
      if (use_model_.load()) {
        tryEnableModel();
      } else {
        model_detector_.unloadModel();
      }
      RCLCPP_INFO(this->get_logger(), "当前模式: %s", use_model_.load() ? "模型" : "HSV");
    } else if (name == "infer_backend" || name == "model_path" || name == "model_path_cpu" ||
               name == "model_path_bpu" || name == "model_input_width" ||
               name == "model_input_height" || name == "ort_threads") {
      scheduleModelReload(name.c_str());
    } else if (name == "conf_threshold" || name == "model_nms_threshold") {
      // V-09：阈值只影响 decode()，不重载模型
      const float conf = static_cast<float>(newDouble("conf_threshold", getDouble("conf_threshold")));
      const float nms = static_cast<float>(newDouble("model_nms_threshold", getDouble("model_nms_threshold")));
      model_detector_.setDecodeParams(conf, nms);
      RCLCPP_INFO(this->get_logger(), "解码阈值更新: conf=%.2f nms=%.2f", conf, nms);
    } else if (name == "hsv_fallback") {
        hsv_fallback_.store(p.as_bool());
        RCLCPP_INFO(get_logger(), "hsv_fallback = %s", p.as_bool() ? "true" : "false");
    } else if (name == "debug_force_hint") {
        debug_force_hint_.store(std::clamp(static_cast<int>(p.as_int()), -1, 2));
        RCLCPP_INFO(get_logger(), "debug_force_hint = %d（-1=听MCU）",
                    debug_force_hint_.load());
    } else if (name == "model_default_target") {
      model_default_target_ = clampTargetId(static_cast<int>(paramAsInt(p)));
      RCLCPP_INFO(this->get_logger(),
                  "无串口提示时的兜底目标: %d (0=不瞄准, 1=前哨站, 2=基地)", model_default_target_);
    } else if (name == "model_result_max_age_ms") {
      model_detector_.setMaxResultAgeMs(
          effectiveMaxResultAgeMs(static_cast<int>(paramAsInt(p))));
    }

    if (name.rfind("offset_", 0) == 0) {
      int t = 0, d = 0;
      if (sscanf(name.c_str(), "offset_%d_%d", &t, &d) == 2 && t >= 0 && t < 3 && d >= 0 && d < 4) {
        offset_lookup_[static_cast<size_t>(t)][static_cast<size_t>(d)] = paramAsDouble(p);
        RCLCPP_INFO(this->get_logger(), "offset_%d_%d updated: %.2f", t, d, paramAsDouble(p));
      }
    }
  }

  // ==================== 录制转发话题 ====================
  // /dart_debug/* -> /debug_record/*，仅 enable_record=true 时创建，
  // 避免不开录制时白白占用话题和转发带宽
  void setupRecordTopics() {
    if (debug_record_image_pub_) return;  // 已创建
    debug_record_mask_pub_ = this->create_publisher<sensor_msgs::msg::CompressedImage>(
        "/debug_record/mask_compressed", 10);
    debug_record_image_pub_ = this->create_publisher<sensor_msgs::msg::CompressedImage>(
        "/debug_record/image_compressed", 10);
    debug_record_mask_sub_ = this->create_subscription<sensor_msgs::msg::CompressedImage>(
        "/dart_debug/mask_compressed", 10,
        [this](const sensor_msgs::msg::CompressedImage::SharedPtr msg) {
          if (debug_record_mask_pub_) debug_record_mask_pub_->publish(*msg);
        });
    debug_record_image_sub_ = this->create_subscription<sensor_msgs::msg::CompressedImage>(
        "/dart_debug/image_compressed", 10,
        [this](const sensor_msgs::msg::CompressedImage::SharedPtr msg) {
          if (debug_record_image_pub_) debug_record_image_pub_->publish(*msg);
        });
    RCLCPP_INFO(this->get_logger(), "录制话题已开启 (/debug_record/*)");
  }

  void teardownRecordTopics() {
    if (!debug_record_image_pub_) return;  // 本来就未创建
    debug_record_mask_sub_.reset();
    debug_record_image_sub_.reset();
    debug_record_mask_pub_.reset();
    debug_record_image_pub_.reset();
    RCLCPP_INFO(this->get_logger(), "录制话题已关闭 (/debug_record/*)");
  }

  // ==================== 图像订阅 ====================
  // 显式传入两个话题名：在参数回调里调用时 get_parameter 读到的还是旧值（见 applyParam）
  void createImageSubscription(const std::string& raw_topic, const std::string& compressed_topic) {
    image_sub_.reset();
    image_compressed_sub_.reset();
    // QoS 必须和发布端匹配，否则一帧都收不到（而且是静默的，没有任何报错）。
    // hik_camera 侧 use_sensor_data_qos=true 时发布端是 BEST_EFFORT；
    // 而 create_subscription(topic, 10, ...) 默认是 RELIABLE，
    // RELIABLE 订阅端与 BEST_EFFORT 发布端不兼容 -> 图像话题永远不通。
    // 这里统一用 SensorDataQoS（KEEP_LAST + BEST_EFFORT），与 image_transport 的
    // 默认图像管线一致，且能同时兼容发布端的两种设置。
    // 深度取 1：图像来得比处理快时宁可丢旧的也不要堆积，积压只会让瞄准变迟钝。
    rclcpp::QoS qos(rclcpp::SensorDataQoS().keep_last(1));
    // 优先用相机端直出的 JPEG：1280x720 raw 每帧 2.76MB，Fast DDS 实测
    // 只能送出 2~6fps；JPEG 约 100KB，可以跟满相机帧率。
    if (!compressed_topic.empty()) {
      image_compressed_sub_ =
          this->create_subscription<sensor_msgs::msg::CompressedImage>(
              compressed_topic, qos,
              std::bind(&DartAimNode::imageCallbackCompressed, this, std::placeholders::_1));
      RCLCPP_INFO(this->get_logger(), "图像源: %s (JPEG)", compressed_topic.c_str());
      if (image_compressed_sub_ && raw_topic != "/image_raw") {
        RCLCPP_WARN(this->get_logger(),
                    "image_topic_compressed 非空，image_topic(%s) 被忽略；要切 raw 请把前者置空",
                    raw_topic.c_str());
      }
    } else {
      image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
          raw_topic, qos, std::bind(&DartAimNode::imageCallback, this, std::placeholders::_1));
      RCLCPP_INFO(this->get_logger(), "图像源: %s (raw)", raw_topic.c_str());
    }
  }

  // ==================== 图像回调（核心处理流程） ====================
  void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg) {
    // 保持 cv_bridge 共享指针存活，确保 ROI 视图数据有效
    auto cv_image = cv_bridge::toCvShare(msg, "bgr8");
    processImage(cv_image->image, msg->header);
  }

  // 压缩图回调：相机端直接发 JPEG（约 100KB），避免 2.76MB raw 图
  // 在 Fast DDS 上实测只有 2~6fps 的吞吐。
  void imageCallbackCompressed(const sensor_msgs::msg::CompressedImage::SharedPtr msg) {
    cv::Mat image = cv::imdecode(msg->data, cv::IMREAD_COLOR);
    if (image.empty()) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "JPEG 解码失败，丢帧");
      return;
    }
    processImage(image, msg->header);
  }

  void processImage(const cv::Mat& image, const std_msgs::msg::Header& header) {
    const auto t_start = std::chrono::steady_clock::now();
    last_frame_size_ = image.size();

    // ── 1) 先读 MCU 状态（V-34：本帧的偏移/目标选择要用最新的提示，不能用上一帧的）──
    // getMcuStatus() 统一封装 use_serial=true 的串口路径与 false 的 McuState 话题路径；
    // 从未收到过有效数据、或超过 SERIAL_STALE_MS 没更新时 valid=false，
    // 此时模型模式走兜底目标，HSV 模式不瞄准（见 selectTarget）
    const McuStatus mcu = getMcuStatus();
    if (mcu.valid) {
      current_target_ = mcu.target;
      current_dart_id_ = mcu.dart_id;
    }
    const bool model_mode = use_model_.load() && model_detector_.isReady();
    // 本帧"打哪个"：调试强制提示优先（现场验证用）；否则有 MCU 提示听下位机的；
    // 没有则模型模式用兜底目标，HSV 模式不瞄准
    const int forced = debug_force_hint_.load();
    const int aim_hint = forced >= 0 ? forced
                                     : (mcu.valid ? current_target_
                                                  : (model_mode ? model_default_target_ : 0));

    // ── 2) 裁剪中心区域（ROI 视图，零拷贝）──
    cv::Mat cropped = image_processor_.cropCenter(
        image, image_params_.crop_width, image_params_.crop_height);
    const int cx = cropped.cols / 2;
    const int cy = cropped.rows / 2;
    coord_calculator_.updateOffset(offset_lookup_, aim_hint, current_dart_id_);

    // ── 3) 目标检测（HSV / 模型 切换）──
    // 两种模式的预处理完全独立：模型模式只把裁剪图交给模型自己处理，
    // 不再做 HSV 阈值/灰度那套传统 CV 预处理（结果也用不上）
    std::vector<yq_dart_aim::TargetInfo> targets;
    cv::Mat mask;  // 仅 HSV 模式产生；模型模式为空

    // 调试图限速**每帧只能判一次**：debugDue() 会推进 last_debug_time_，
    // 在同一帧里判两次的话第二次必然是 false，会导致调试图永远发不出去。
    // 订阅者门控：无订阅者时不做 clone/画框/标注，省主回调 CPU；
    // mask 与 image 的订阅者可能不同，分别判断。
    const bool debug_image_wanted =
        (compressed_image_pub_ && compressed_image_pub_->get_subscription_count() > 0) ||
        (use_model_.load() && model_debug_compressed_pub_ &&
         model_debug_compressed_pub_->get_subscription_count() > 0);
    const bool debug_mask_wanted =
        publish_compressed_mask_.load() && compressed_mask_pub_ &&
        compressed_mask_pub_->get_subscription_count() > 0;
    const bool debug_this_frame = publish_debug_image_.load() && debugDue() &&
                                  (debug_image_wanted || debug_mask_wanted);

    cv::Mat debug_base;
    if (model_mode) {
      // 模型模式：异步提交裁剪图（上一帧未消费时 submit 内部直接跳过），取最新结果
      model_detector_.submit(cropped);
      targets = model_detector_.getResults();
      // 只有图像话题有订阅者时才 clone/画框；只订阅 mask 时不必生成调试图
      if (debug_this_frame && debug_image_wanted) {
        debug_base = cropped.clone();
        drawModelDetections(debug_base, targets);
      }
    } else {
      // HSV 模式：裁剪图 -> 二值化 -> 形态学，灰度图用于亚像素加权质心
      mask = image_processor_.processCropped(cropped, image_params_);
      cv::Mat gray;
      cv::cvtColor(cropped, gray, cv::COLOR_BGR2GRAY);
      targets = target_detector_.detect(mask, gray, detect_params_);
    }

    // ── 4) 目标选择 ──
    // 下位机的 enemy 字段指定打哪个目标：1=前哨站(s0_o6)、2=基地(s1_o7)、0=无目标
    // 模型类别 id 与 enemy 不是同一个编号体系，必须查表映射，不能直接比
    cv::Point2f target(-1, -1);
    // 对外发布用原始质心：模型模式取 SG 滤波前的 t.center，HSV 取 selectTarget 的结果。
    cv::Point2f raw_center(-1, -1);
    bool used_hsv_fallback = false;
    int selected_class_id = -1;
    float selected_confidence = 0.0f;
    if (model_mode) {
      const int want_class = yq_dart_aim::ModelDetector::classIdForTarget(aim_hint);
      if (want_class >= 0) {
        const uint64_t seq = model_detector_.resultSeq();
        for (const auto& t : targets) {
          if (t.class_id == want_class) {
            // 异步推理下同一批结果会被多帧重复读到，时序滤波只在出现新结果时
            // 推入样本，否则等效于把同一个坐标重复喂 6 次（2Hz 检测 @13fps 图像）
            if (seq != last_result_seq_) {
              filtered_x_ = sg_filter_x_.push(t.center.x);
              last_result_seq_ = seq;
            }
            raw_center = t.center;
            selected_class_id = t.class_id;
            selected_confidence = t.confidence;
            target = cv::Point2f(filtered_x_, t.center.y);
            break;
          }
        }
      }
      if (target.x < 0) {
        sg_filter_x_.reset();  // 目标丢失/被要求不瞄准，重置滤波器
        last_result_seq_ = 0;
        // 模型空帧兜底：本赛季绿色目标/基地小装甲不在模型类别里，
        // 模型没选到目标时退到绿色 HSV（与短焦同阈值），保长焦链路不断。
        if (hsv_fallback_.load()) {
          mask = image_processor_.processCropped(cropped, image_params_);
          cv::Mat gray;
          cv::cvtColor(cropped, gray, cv::COLOR_BGR2GRAY);
          const auto hsv_targets = target_detector_.detect(mask, gray, detect_params_);
          target = target_detector_.selectTarget(hsv_targets, aim_hint);
          if (target.x >= 0) {
            raw_center = target;
            selected_class_id = -1;
            selected_confidence = 0.0f;
            used_hsv_fallback = true;
          }
        }
      }
    } else {
      target = target_detector_.selectTarget(targets, aim_hint);
      if (target.x >= 0) raw_center = target;
    }

    // 坐标计算：瞄准中心 = 图像中心 + 偏移补偿
    // （全流程只有这一处施加偏移，CoordinateCalculator::calculate() 内部不再叠加）
    const cv::Point center_img(cx + static_cast<int>(coord_calculator_.getCurrentOffsetX()),
                               cy + static_cast<int>(calc_params_.offset_y));

    // ── 5) 瞄准判定（V-15：按时间而不是按帧数，换帧率不改变时间语义）──
    yq_dart_aim::AimResult aim_result;
    bool aimed = false;
    float send_err = 0.0f;  // 本路要下发的 yaw 误差（×p_err、死区后），随检测消息带出供融合前对照
    if (target.x >= 0) {
      aim_result = coord_calculator_.calculate(target, center_img, calc_params_);

      if (std::abs(aim_result.err_x) < yq_dart_aim::AIM_THRESHOLD) {
        if (!aim_steady_active_) {
          aim_steady_active_ = true;
          aim_steady_since_ = t_start;
        }
      } else {
        aim_steady_active_ = false;
      }
      const auto steady_ms = aim_steady_active_
                                 ? std::chrono::duration_cast<std::chrono::milliseconds>(
                                       t_start - aim_steady_since_).count()
                                 : 0;
      aimed = aim_steady_active_ && steady_ms >= yq_dart_aim::AIM_STEADY_MS;
      const float aim_info = aimed ? 1.0f : 0.0f;

      if (aimed && std::abs(aim_result.err_x) < yq_dart_aim::AIM_DEAD_ZONE) {
        send_err = 0.0f;
      } else {
        send_err = static_cast<float>(aim_result.scaled_err_x);
      }

      geometry_msgs::msg::Point pt;
      pt.x = aim_result.scaled_err_x;
      pt.y = aim_result.scaled_err_y;
      pt.z = 0;
      debug_pub_->publish(pt);

      {
        std::lock_guard<std::mutex> sl(status_mutex_);
        status_err_x_ = aim_result.err_x;
        status_aiming_ = aimed;
      }

      serial_manager_.send(send_err, aim_info);
    } else {
      aim_steady_active_ = false;
      serial_manager_.send(0.0f, 0.0f);
      std::lock_guard<std::mutex> sl(status_mutex_);
      status_err_x_ = 0.0;
      status_aiming_ = false;
    }

    // ── 6) 发布本帧检测结果（供融合节点跨相机仲裁）──
    {
      yq_dart_aim::msg::DartDetection detection_msg;
      detection_msg.header = header;  // stamp 使用图像帧时间
      detection_msg.valid = target.x >= 0;
      detection_msg.target_type = aim_hint;
      detection_msg.dart_id = current_dart_id_;
      detection_msg.class_id = selected_class_id;
      detection_msg.confidence = selected_confidence;
      detection_msg.center_x = detection_msg.valid ? raw_center.x : 0.0f;
      detection_msg.center_y = detection_msg.valid ? raw_center.y : 0.0f;
      detection_msg.err_x = detection_msg.valid ? static_cast<float>(aim_result.err_x) : 0.0f;
      detection_msg.err_y = detection_msg.valid ? static_cast<float>(aim_result.err_y) : 0.0f;
      detection_msg.send_err = detection_msg.valid ? send_err : 0.0f;
      detection_msg.aimed = aimed;
      detection_msg.mode = model_mode ? (used_hsv_fallback ? "hsv" : "model") : "hsv";
      detection_pub_->publish(detection_msg);
    }

    // ── 7) 串口调试话题 ──
    // 仅 use_serial=true（单相机直连 MCU）时镜像串口状态；unified 架构下串口归
    // fusion 节点独占，/mcu_state、/serial_debug 由 fusion 发布，这里不再重复。
    if (use_serial_.load()) {
      // 运行期 false→true 切换时懒创建镜像话题（启动时未创建）
      if (!serial_pub_) {
        serial_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("/serial", 10);
        serial_debug_pub_ = this->create_publisher<std_msgs::msg::String>("/serial_debug", 10);
      }
      std_msgs::msg::Float32MultiArray serial_msg;
      // 保持 3 个元素（target, dart, encoder），下游 Foxglove 布局/tune.py 按此解析；
      // "是否在 500ms 内收到过包"看 STATUS 的 serial_connected
      serial_msg.data = {static_cast<float>(current_target_),
                         static_cast<float>(current_dart_id_), mcu.encoder_angle};
      serial_pub_->publish(serial_msg);

      const std::string hex = serial_manager_.getLastRxHex();
      if (!hex.empty()) {
        std_msgs::msg::String debug_msg;
        debug_msg.data = hex;
        serial_debug_pub_->publish(debug_msg);
      }
    }

    // ── 8) 调试图（交给调试线程编码发布，不占图像回调）──
    if (debug_this_frame) {
      cv::Mat debug_vis;
      // 只有图像话题有订阅者时才 clone/画标注；mask 订阅者只走下面的 mask 分支
      if (debug_image_wanted) {
        // 模型模式下 debug_base 已经画好检测框；HSV 模式为空，clone 原图
        debug_vis = debug_base.empty() ? cropped.clone() : std::move(debug_base);
        // 画调试图标注（十字瞄准线 + 目标点）
        cv::drawMarker(debug_vis, center_img, cv::Scalar(255, 0, 0), cv::MARKER_CROSS, 20, 2);
        if (target.x >= 0) {
          cv::circle(debug_vis, center_img, 6, cv::Scalar(255, 0, 0), 2);
          cv::circle(debug_vis, target, 4, cv::Scalar(0, 255, 0), -1);
        }
      }
      std::lock_guard<std::mutex> lock(debug_mutex_);
      debug_img_ = std::move(debug_vis);
      debug_mask_ = debug_mask_wanted ? mask : cv::Mat();
      debug_header_ = header;
      if (!debug_img_.empty() || !debug_mask_.empty()) {
        new_debug_frame_.store(true);
      }
    }

    // ── 9) 帧率统计（给 STATUS）──
    ++frame_count_;
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                             t_start - fps_window_start_).count();
    if (elapsed >= 1000) {
      measured_fps_ = static_cast<double>(frame_count_) * 1000.0 / static_cast<double>(elapsed);
      frame_count_ = 0;
      fps_window_start_ = t_start;
    }
  }

  // 调试图限速：最多 debug_max_fps_ 帧/秒
  //
  // 注意：这里必须用单调时钟，不能用 msg->header.stamp。
  // 主回调本身会丢帧（相机 58fps、处理 27fps），相邻帧的相机时间戳
  // 可能 17ms / 34ms 交替；用 header.stamp 配合 33ms 周期会把大量帧误判掉
  // （实测限速 30fps 只发出 11fps）。单调时钟按真实经过时间判，行为稳定。
  bool debugDue() {
    const double period = 1.0 / static_cast<double>(std::max(1, debug_max_fps_));
    const double t = std::chrono::duration<double>(
                         std::chrono::steady_clock::now().time_since_epoch())
                         .count();
    // 留 5ms（且不超过周期的 20%）容差：主回调帧间隔与限速周期很接近时
    // （例如主回调 32fps、限速 30fps），严格比较会变成「每两帧放行一帧」，
    // 实测 30fps 只发出 11fps。容差让实际输出贴近主回调频率。
    const double tol = std::min(0.005, period * 0.2);
    if (last_debug_time_ > 0.0 && (t - last_debug_time_) < period - tol) return false;
    last_debug_time_ = t;
    return true;
  }

  // 调试图只给人看，编码前统一缩到 640 宽。
  // 1280x720 JPEG 编码在推理线程满载时会被挤到 20~30ms/张，
  // 缩到 640x360 后编码量降到 1/4，调试发布频率不再被编码拖住。
  static cv::Mat shrinkForDebug(const cv::Mat& img) {
    if (img.cols <= 640) return img;
    cv::Mat small;
    const int w = 640;
    const int h = std::max(1, img.rows * w / img.cols);
    cv::resize(img, small, cv::Size(w, h), 0, 0, cv::INTER_AREA);
    return small;
  }

  // ==================== 调试图像发布（调试线程）====================
  void publishDebugImages(const cv::Mat& img, const cv::Mat& mask,
                          const std_msgs::msg::Header& header) {
    try {
      // 发布前再查一次订阅者：主回调检查后订阅者可能已断开，
      // 无订阅者就不编码；/dart_debug 与 /model_debug 可能被不同订阅者使用。
      const bool image_wanted =
          compressed_image_pub_ && compressed_image_pub_->get_subscription_count() > 0;
      const bool model_wanted = use_model_.load() && model_debug_compressed_pub_ &&
                                model_debug_compressed_pub_->get_subscription_count() > 0;
      if (!img.empty() && (image_wanted || model_wanted)) {
        try {
          std::vector<unsigned char> buf;
          std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, 80};
          if (cv::imencode(".jpg", shrinkForDebug(img), buf, params)) {
            sensor_msgs::msg::CompressedImage comp_msg;
            comp_msg.header = header;
            comp_msg.format = "jpeg";
            comp_msg.data.assign(buf.begin(), buf.end());
            if (image_wanted) {
              compressed_image_pub_->publish(comp_msg);
            }
            // 模型模式下 /model_debug 与 /dart_debug 是同一张图（框+十字都在上面），
            // 复用同一份 JPEG 编码，避免每帧编码两次。
            if (model_wanted) {
              model_debug_compressed_pub_->publish(comp_msg);
            }
          }
        } catch (const std::exception& e) {
          RCLCPP_WARN(this->get_logger(), "failed publish compressed image: %s", e.what());
        }
      }

      // 压缩 mask（模型模式下没有 mask，跳过）
      const bool mask_wanted = publish_compressed_mask_.load() && compressed_mask_pub_ &&
                               compressed_mask_pub_->get_subscription_count() > 0;
      if (mask_wanted && !mask.empty()) {
        try {
          std::vector<unsigned char> mbuf;
          if (cv::imencode(".png", shrinkForDebug(mask), mbuf)) {
            sensor_msgs::msg::CompressedImage mcomp;
            mcomp.header = header;
            mcomp.format = "png";
            mcomp.data.assign(mbuf.begin(), mbuf.end());
            compressed_mask_pub_->publish(mcomp);
          }
        } catch (const std::exception& e) {
          RCLCPP_WARN(this->get_logger(), "failed publish compressed mask: %s", e.what());
        }
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN(this->get_logger(), "failed publish debug images: %s", e.what());
    }
  }

  // ==================== 调试发布线程循环 ====================
  void debugPublishLoop() {
    while (!stop_debug_.load()) {
      while (!new_debug_frame_.load() && !stop_debug_.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
      if (stop_debug_.load()) break;

      cv::Mat img, mask;
      std_msgs::msg::Header header;
      {
        std::lock_guard<std::mutex> lock(debug_mutex_);
        img = std::move(debug_img_);
        mask = std::move(debug_mask_);
        header = debug_header_;
        new_debug_frame_.store(false);
      }
      // 只订阅 mask（没有图像订阅者）时 img 为空但 mask 非空，也必须进发布函数：
      // 以前只看 img 导致「只订阅 /dart_debug/mask_compressed」永远收不到掩膜。
      if (!img.empty() || !mask.empty()) {
        publishDebugImages(img, mask, header);
      }
    }
  }

  void publishHeartbeat() {
    std_msgs::msg::Header h;
    h.stamp = this->now();
    h.frame_id = "dart_aim";
    heartbeat_pub_->publish(h);
  }

  // ==================== 成员变量 ====================
  // 模块实例
  yq_dart_aim::ImageProcessor image_processor_;
  yq_dart_aim::TargetDetector target_detector_;
  yq_dart_aim::ModelDetector model_detector_;
  yq_dart_aim::SGFilter7 sg_filter_x_;  // 模型模式下 X 坐标时序平滑
  yq_dart_aim::CoordinateCalculator coord_calculator_;
  yq_dart_aim::SerialManager serial_manager_;

  // 调试发布线程
  std::thread debug_thread_;
  std::mutex debug_mutex_;
  std::atomic<bool> stop_debug_{false};
  std::atomic<bool> new_debug_frame_{false};
  cv::Mat debug_img_;
  cv::Mat debug_mask_;
  std_msgs::msg::Header debug_header_;
  // 调试图限速：相机能到 134fps，但调试图只是给人看的
  int debug_max_fps_ = 10;
  double last_debug_time_ = 0.0;

  // ROS 接口
  rclcpp::Publisher<geometry_msgs::msg::Point>::SharedPtr debug_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr compressed_mask_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr model_debug_compressed_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr serial_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr serial_debug_pub_;
  rclcpp::Publisher<yq_dart_aim::msg::DartDetection>::SharedPtr detection_pub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr heartbeat_pub_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr image_compressed_sub_;
  rclcpp::Subscription<yq_dart_aim::msg::McuState>::SharedPtr mcu_state_sub_;
  OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

  // 转发发布/订阅
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr debug_record_mask_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr debug_record_image_pub_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr debug_record_mask_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr debug_record_image_sub_;

  // 参数缓存（只在执行器线程读写，不加锁）
  yq_dart_aim::ImageProcessParams image_params_;
  yq_dart_aim::DetectParams detect_params_;
  yq_dart_aim::CalcParams calc_params_;
  yq_dart_aim::OffsetLookup offset_lookup_{};

  // 状态
  int current_target_ = 0;
  int current_dart_id_ = 0;
  float rx_angle_ = 0.0f;
  bool mcu_state_fresh_ = false;
  std::chrono::steady_clock::time_point mcu_state_last_valid_{};
  cv::Size last_frame_size_{};           // 用于 crop 参数组合校验；没收到图前为 0x0
  bool aim_steady_active_ = false;        // 误差进入 AIM_THRESHOLD 后开始计时
  std::chrono::steady_clock::time_point aim_steady_since_{};

  // 调试线程会读的开关：必须是原子量（V-17）
  std::atomic<bool> use_serial_{true};
  std::atomic<bool> use_model_{false};
  std::atomic<bool> publish_debug_image_{true};
  std::atomic<bool> publish_compressed_mask_{true};

  int model_default_target_ = 0;
  std::atomic<int> debug_force_hint_{-1};  // -1=听MCU；0/1/2=现场调试强制覆盖
  std::atomic<bool> hsv_fallback_{false};  // 模型空帧时退到绿色 HSV
  yq_dart_aim::InferBackend infer_backend_ = yq_dart_aim::InferBackend::kCpu;
  rclcpp::TimerBase::SharedPtr model_reload_timer_;
  std::string model_reload_reason_;
  uint64_t last_result_seq_ = 0;
  float filtered_x_ = 0.0f;

  // 帧率统计
  std::chrono::steady_clock::time_point fps_window_start_{std::chrono::steady_clock::now()};
  int frame_count_ = 0;
  double measured_fps_ = 0.0;

  // 调参服务
  yq_dart_aim::ParamTuner tuner_;
  rclcpp::TimerBase::SharedPtr tuner_timer_;
  std::string camera_node_;  // 联动调参的相机节点 FQN（camera_node 参数）
  rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedPtr cam_get_client_;
  rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr cam_set_client_;
  rclcpp::TimerBase::SharedPtr cam_sync_timer_;
  std::map<std::string, ParamValue> cam_cache_;   // 1Hz 异步刷新，只在执行器线程读写
  bool cam_cache_logged_ = false;                 // 相机参数第一次拉到后补打一次日志
  std::atomic<bool> remote_pending_{false};       // 有在途的相机 SET 请求
  std::string remote_pending_name_;               // 在途请求的参数名（超时应答用；执行器线程读写）
  std::chrono::steady_clock::time_point remote_sent_at_{};

  // 给 STATUS 用的运行状态快照
  std::mutex status_mutex_;
  double status_err_x_ = 0.0;
  bool status_aiming_ = false;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions options;
  // 自动声明 yaml 里出现的键：好处是能在启动时把"注册表里没有的键"点名告警出来
  // （auditDeclaredParameters），坏处是类型由 yaml 字面量决定 —— getInt/getDouble 已容错
  options.automatically_declare_parameters_from_overrides(true);
  auto node = std::make_shared<DartAimNode>(options);
  rclcpp::spin(node);
  node.reset();  // 先析构节点（停线程、关串口），再 shutdown，避免 "destroying node after shutdown" 警告
  rclcpp::shutdown();
  return 0;
}
