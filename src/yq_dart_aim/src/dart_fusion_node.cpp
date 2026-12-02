// dart_fusion_node：双相机融合节点
//
// 数据流：
//   /tele/detection、/wide/detection → 宽焦映射到长焦 crop 帧 → KF（X/Y 各一个）
//     → FusionArbiter 仲裁 → 偏移表 + offset_y + p_err → 瞄准稳定判定
//     → SerialManager 下发 + /fusion/tx 镜像 + /fusion/status
//
// 其他职责：
//   - 串口唯一所有者：RX → /mcu_state（RX 触发 + 10Hz 刷新 fresh）
//   - sysfs 1Hz 清点相机，2s debounce 后异步切换 aim 节点的 use_model
//   - /fusion/debug_image：≤ debug_max_fps 解码叠加
//   - /dart_fusion/heartbeat 5Hz
//
// 线程模型：默认单线程执行器。检测回调、参数回调、各定时器都在同一执行器线程，
// 原子量用于运行期参数热更新；检测快照用互斥量保护，避免将来换多线程执行器时出错。

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <rcl_interfaces/msg/parameter_value.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/string.hpp>

#include <opencv2/opencv.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "yq_dart_aim/common/constants.hpp"
#include "yq_dart_aim/common/types.hpp"
#include "yq_dart_aim/coordinate_calculator.hpp"
#include "yq_dart_aim/fusion_arbiter.hpp"
#include "yq_dart_aim/kalman_filter.hpp"
#include "yq_dart_aim/serial_manager.hpp"
#include "yq_dart_aim/msg/dart_detection.hpp"
#include "yq_dart_aim/msg/dart_fusion_status.hpp"
#include "yq_dart_aim/msg/mcu_state.hpp"

namespace {

using namespace std::chrono_literals;

double steadyNowSeconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

std::string trimAscii(std::string s) {
    const auto not_space = [](unsigned char c) { return !std::isspace(c) && c != '\0'; };
    s.erase(s.begin(), std::find_if(s.begin(), s.end(), not_space));
    s.erase(std::find_if(s.rbegin(), s.rend(), not_space).base(), s.end());
    return s;
}

std::string toLowerAscii(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

// 读 sysfs 下的小文本文件（idVendor/idProduct/serial），文件不存在时返回空串
std::string readSysfsText(const std::filesystem::path& path) {
    std::ifstream f(path);
    if (!f) return {};
    std::string line;
    std::getline(f, line);
    return trimAscii(line);
}

int clampTargetId(int v) { return std::clamp(v, 0, yq_dart_aim::MAX_TARGET_ID); }
int clampDartId(int v) { return std::clamp(v, 0, yq_dart_aim::MAX_DART_ID); }

}  // namespace

namespace yq_dart_aim {

class DartFusionNode : public rclcpp::Node {
public:
    DartFusionNode() : rclcpp::Node("dart_fusion_node") {
        for (auto& v : offset_values_) v.store(0.0);

        declareParameters();

        // ── 串口初始化（fusion 独占 /dev/ttyACM0）──
        serial_manager_.setLogCallback([this](LogLevel level, const std::string& message) {
            switch (level) {
                case LogLevel::DEBUG:
                    RCLCPP_DEBUG(this->get_logger(), "%s", message.c_str());
                    break;
                case LogLevel::INFO:
                    RCLCPP_INFO(this->get_logger(), "%s", message.c_str());
                    break;
                case LogLevel::WARN:
                    RCLCPP_WARN(this->get_logger(), "%s", message.c_str());
                    break;
                case LogLevel::ERROR:
                    RCLCPP_ERROR(this->get_logger(), "%s", message.c_str());
                    break;
            }
        });
        serial_manager_.setRxTimeoutMs(serial_rx_timeout_ms_.load());
        serial_manager_.initialize(usart_port_, static_cast<int>(bound_rate_.load()));
        serial_manager_.setEnabled(true);
        serial_manager_.startMonitoring();

        // ── ROS 接口 ──
        tele_sub_ = create_subscription<msg::DartDetection>(
            "tele/detection", 10, [this](msg::DartDetection::SharedPtr m) {
                onDetection(std::move(m), tele_latest_);
            });
        wide_sub_ = create_subscription<msg::DartDetection>(
            "wide/detection", 10, [this](msg::DartDetection::SharedPtr m) {
                onDetection(std::move(m), wide_latest_);
            });
        // 调试图默认关：不创建订阅/发布，话题树里干脆没有 /fusion/debug_image；
        // param set publish_debug_image true 时懒创建（见 onParamChange）。
        if (publish_debug_image_.load()) {
            enableDebugImage();
        }

        mcu_pub_ = create_publisher<msg::McuState>("mcu_state", 10);
        status_pub_ = create_publisher<msg::DartFusionStatus>("fusion/status", 10);
        // 注意：/serial 已被现有 dart_aim_node 占用（MCU 状态镜像），融合 TX 镜像走 /fusion/tx
        tx_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>("fusion/tx", 10);
        serial_debug_pub_ = create_publisher<std_msgs::msg::String>("serial_debug", 10);
        heartbeat_pub_ = create_publisher<std_msgs::msg::Header>("dart_fusion/heartbeat", 10);

        // 模式切换客户端（只在相机清点变化、debounce 后调用）
        tele_param_client_ = create_client<rcl_interfaces::srv::SetParameters>(
            "/dart_aim_node/set_parameters");
        wide_param_client_ = create_client<rcl_interfaces::srv::SetParameters>(
            "/dart_aim_wide/set_parameters");

        // 参数热更新：所有映射/KF 相关值都在回调里写原子量
        param_cb_handle_ = add_on_set_parameters_callback(
            [this](const std::vector<rclcpp::Parameter>& params) { return onParamChange(params); });

        // 融合主循环 60Hz：即使两路检测都停了，也要按时推 COASTING/NO_DATA 与串口
        fusion_timer_ = create_wall_timer(16ms, [this]() { fusionLoop(); });
        // MCU 状态 10Hz 刷新 fresh 标志
        mcu_timer_ = create_wall_timer(100ms, [this]() { publishMcuState(); });
        // 相机 sysfs 清点 1Hz
        inventory_timer_ = create_wall_timer(1s, [this]() { inventoryTimer(); });
        // 心跳 5Hz
        heartbeat_timer_ = create_wall_timer(200ms, [this]() { publishHeartbeat(); });

        last_kf_time_s_ = steadyNowSeconds();
        RCLCPP_INFO(get_logger(),
                    "DartFusionNode started (port=%s, p_err=%.2f, mapping=%s, default_target=%d)",
                    usart_port_.c_str(), p_err_.load(),
                    mapping_calibrated_.load() ? "calibrated" : "uncalibrated",
                    default_target_.load());
    }

    ~DartFusionNode() override { serial_manager_.stopMonitoring(); }

private:
    // ==================== 参数声明 ====================
    void declareParameters() {
        usart_port_ = declare_parameter<std::string>("usart_port", "/dev/ttyACM0");
        bound_rate_.store(declare_parameter<int>("bound_rate", 115200));
        serial_rx_timeout_ms_.store(declare_parameter<int>("serial_rx_timeout_ms", 3000));

        p_err_.store(declare_parameter<double>("p_err", 8.0));
        offset_y_.store(declare_parameter<double>("offset_y", 0.0));

        static const double kOffsetDefaults[3][4] = {
            {35.0, 35.0, 35.0, 35.0},
            {35.0, 35.0, 35.0, 35.0},
            {12.0, 29.0, 34.0, 30.0},
        };
        for (int t = 0; t < 3; ++t) {
            for (int d = 0; d < 4; ++d) {
                const std::string name =
                    "offset_" + std::to_string(t) + "_" + std::to_string(d);
                offset_values_[static_cast<size_t>(t * 4 + d)].store(
                    declare_parameter<double>(name, kOffsetDefaults[t][d]));
            }
        }

        detection_timeout_ms_.store(declare_parameter<int>("detection_timeout_ms", 300));
        coast_ms_.store(declare_parameter<int>("coast_ms", 500));
        hysteresis_frames_.store(declare_parameter<int>("hysteresis_frames", 3));

        // 光学默认：长焦 40mm / 短焦 12mm，同传感器像元尺寸 → 像素尺度 k=40/12。
        // 铅垂线安装约束下 bx≈0，by=基线偏移，现场用 calibrate_dual.py 精标。
        wide_to_tele_scale_.store(declare_parameter<double>("wide_to_tele_scale", 40.0 / 12.0));
        wide_to_tele_offset_x_.store(declare_parameter<double>("wide_to_tele_offset_x", 0.0));
        wide_to_tele_offset_y_.store(declare_parameter<double>("wide_to_tele_offset_y", 0.0));
        mapping_calibrated_.store(declare_parameter<bool>("mapping_calibrated", false));

        // 各向异性过程噪声：目标水平移动为主（q_x 大），垂直极小幅（q_y 小）
        kf_q_x_.store(declare_parameter<double>("kf_q_x", 200.0));
        kf_q_y_.store(declare_parameter<double>("kf_q_y", 5.0));
        kf_r_tele_.store(declare_parameter<double>("kf_r_tele", 4.0));
        // 宽焦原生像素噪声（映射到长焦帧时 ×k²≈11 倍 → 逆方差加权天然偏向长焦）
        kf_r_wide_.store(declare_parameter<double>("kf_r_wide", 4.0));
        gate_chi2_.store(declare_parameter<double>("gate_chi2", 9.0));

        // 锁定状态机（aim_information=1 = 发射许可）：语义是「收敛稳定 + 在发射容差内」，
        // 不是「必须压到某个像素精度」；持续跟踪超时后逐级放宽容差，保证最终能发射。
        lock_enter_px_.store(declare_parameter<double>("lock_enter_px", 5.0));
        lock_exit_px_.store(declare_parameter<double>("lock_exit_px", 9.0));
        lock_vel_px_s_.store(declare_parameter<double>("lock_vel_px_s", 80.0));
        lock_steady_ms_.store(declare_parameter<int>("lock_steady_ms", 200));
        // 放宽段：连续跟踪满 aim_relax_after_ms 后，容差/速度门限放宽，避免稳态误差卡死永不发射
        aim_relax_after_ms_.store(declare_parameter<int>("aim_relax_after_ms", 2500));
        lock_enter_max_px_.store(declare_parameter<double>("lock_enter_max_px", 12.0));
        lock_exit_max_px_.store(declare_parameter<double>("lock_exit_max_px", 18.0));

        tele_serial_ = declare_parameter<std::string>("tele_serial", "DA6038614");
        wide_serial_ = declare_parameter<std::string>("wide_serial", "DA6038615");
        default_target_.store(clampTargetId(declare_parameter<int>("default_target", 2)));

        debug_max_fps_.store(std::max(1, static_cast<int>(declare_parameter<int>("debug_max_fps", 10))));
        // 融合调试图默认关：融合层只需要数值（/fusion/tx 的 yaw 偏移 + 锁定标志），
        // 图像验证用两路各自的调试图；需要时 param set 打开。
        publish_debug_image_.store(declare_parameter<bool>("publish_debug_image", false));
        debug_image_topic_ = declare_parameter<std::string>("debug_image_topic", "/tele/image_raw/jpeg");

        crop_width_.store(std::max(1, static_cast<int>(declare_parameter<int>("crop_width", 1280))));
        crop_height_.store(std::max(1, static_cast<int>(declare_parameter<int>("crop_height", 720))));

        kf_x_ = KalmanFilter(kf_q_x_.load(), gate_chi2_.load());
        kf_y_ = KalmanFilter(kf_q_y_.load(), gate_chi2_.load());
    }

    rcl_interfaces::msg::SetParametersResult onParamChange(
        const std::vector<rclcpp::Parameter>& params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;

        for (const auto& p : params) {
            const std::string& name = p.get_name();
            if (name == "p_err") {
                p_err_.store(p.as_double());
            } else if (name == "offset_y") {
                offset_y_.store(p.as_double());
            } else if (name == "detection_timeout_ms") {
                detection_timeout_ms_.store(std::max(0, static_cast<int>(p.as_int())));
            } else if (name == "coast_ms") {
                coast_ms_.store(std::max(0, static_cast<int>(p.as_int())));
            } else if (name == "hysteresis_frames") {
                hysteresis_frames_.store(std::max(1, static_cast<int>(p.as_int())));
            } else if (name == "wide_to_tele_scale") {
                wide_to_tele_scale_.store(p.as_double());
            } else if (name == "wide_to_tele_offset_x") {
                wide_to_tele_offset_x_.store(p.as_double());
            } else if (name == "wide_to_tele_offset_y") {
                wide_to_tele_offset_y_.store(p.as_double());
            } else if (name == "mapping_calibrated") {
                mapping_calibrated_.store(p.as_bool());
                RCLCPP_INFO(get_logger(), "mapping_calibrated = %s",
                            p.as_bool() ? "true" : "false");
            } else if (name == "kf_q_x") {
                kf_q_x_.store(std::max(0.0, p.as_double()));
            } else if (name == "kf_q_y") {
                kf_q_y_.store(std::max(0.0, p.as_double()));
            } else if (name == "kf_r_tele") {
                kf_r_tele_.store(std::max(0.0, p.as_double()));
            } else if (name == "kf_r_wide") {
                kf_r_wide_.store(std::max(0.0, p.as_double()));
            } else if (name == "gate_chi2") {
                gate_chi2_.store(std::max(0.0, p.as_double()));
            } else if (name == "lock_enter_px") {
                lock_enter_px_.store(std::max(0.0, p.as_double()));
            } else if (name == "lock_exit_px") {
                lock_exit_px_.store(std::max(0.0, p.as_double()));
            } else if (name == "lock_vel_px_s") {
                lock_vel_px_s_.store(std::max(0.0, p.as_double()));
            } else if (name == "lock_steady_ms") {
                lock_steady_ms_.store(std::max(0, static_cast<int>(p.as_int())));
            } else if (name == "aim_relax_after_ms") {
                aim_relax_after_ms_.store(std::max(0, static_cast<int>(p.as_int())));
            } else if (name == "lock_enter_max_px") {
                lock_enter_max_px_.store(std::max(0.0, p.as_double()));
            } else if (name == "lock_exit_max_px") {
                lock_exit_max_px_.store(std::max(0.0, p.as_double()));
            } else if (name == "default_target") {
                default_target_.store(clampTargetId(static_cast<int>(p.as_int())));
            } else if (name == "debug_max_fps") {
                debug_max_fps_.store(std::max(1, static_cast<int>(p.as_int())));
            } else if (name == "publish_debug_image") {
                publish_debug_image_.store(p.as_bool());
                if (p.as_bool()) {
                    enableDebugImage();
                } else {
                    // 关掉即撤订阅/发布：停止收流，话题从图里消失
                    image_sub_.reset();
                    debug_image_pub_.reset();
                }
            } else if (name == "crop_width") {
                crop_width_.store(std::max(1, static_cast<int>(p.as_int())));
            } else if (name == "crop_height") {
                crop_height_.store(std::max(1, static_cast<int>(p.as_int())));
            } else if (name == "tele_serial") {
                std::lock_guard<std::mutex> lock(serial_cfg_mutex_);
                tele_serial_ = p.as_string();
            } else if (name == "wide_serial") {
                std::lock_guard<std::mutex> lock(serial_cfg_mutex_);
                wide_serial_ = p.as_string();
            } else if (name == "serial_rx_timeout_ms") {
                serial_rx_timeout_ms_.store(std::max(0, static_cast<int>(p.as_int())));
                serial_manager_.setRxTimeoutMs(serial_rx_timeout_ms_.load());
            } else if (name.rfind("offset_", 0) == 0) {
                int t = -1;
                int d = -1;
                if (sscanf(name.c_str(), "offset_%d_%d", &t, &d) == 2 && t >= 0 && t < 3 &&
                    d >= 0 && d < 4) {
                    offset_values_[static_cast<size_t>(t * 4 + d)].store(p.as_double());
                }
            }
        }
        return result;
    }

    // ==================== 检测快照 ====================
    struct LaneSnapshot {
        bool valid = false;
        double stamp_s = 0.0;  // 接收时刻（单调时钟）
        float center_x = 0.0f;
        float center_y = 0.0f;
        float err_x = 0.0f;  // 该路自算误差（含自己的偏移标定，未乘 p_err）
        float err_y = 0.0f;
        int target_type = 0;
        int dart_id = 0;
    };

    void onDetection(msg::DartDetection::SharedPtr msg, LaneSnapshot& slot) {
        LaneSnapshot snap;
        snap.valid = msg->valid && std::isfinite(msg->center_x) &&
                     std::isfinite(msg->center_y) && msg->center_x >= 0.0f &&
                     msg->center_y >= 0.0f;
        snap.stamp_s = steadyNowSeconds();
        snap.center_x = msg->center_x;
        snap.center_y = msg->center_y;
        snap.err_x = msg->err_x;
        snap.err_y = msg->err_y;
        snap.target_type = msg->target_type;
        snap.dart_id = msg->dart_id;

        std::lock_guard<std::mutex> lock(detection_mutex_);
        slot = snap;
    }

    // ==================== 融合主循环 ====================
    void fusionLoop() {
        const double now_s = steadyNowSeconds();
        const double dt = last_kf_time_s_ > 0.0 ? now_s - last_kf_time_s_ : 0.0;
        last_kf_time_s_ = now_s;

        // KF 参数运行期生效（X/Y 各向异性：水平移动为主，垂直微动）
        kf_x_.setProcessNoise(kf_q_x_.load());
        kf_y_.setProcessNoise(kf_q_y_.load());
        kf_x_.setGateChi2(gate_chi2_.load());
        kf_y_.setGateChi2(gate_chi2_.load());

        LaneSnapshot tele;
        LaneSnapshot wide;
        {
            std::lock_guard<std::mutex> lock(detection_mutex_);
            tele = tele_latest_;
            wide = wide_latest_;
        }

        const double timeout_ms = static_cast<double>(detection_timeout_ms_.load());
        const bool tele_fresh =
            tele.valid && (now_s - tele.stamp_s) * 1000.0 <= timeout_ms;
        const bool wide_fresh =
            wide.valid && (now_s - wide.stamp_s) * 1000.0 <= timeout_ms;

        // 两路都失效时立刻退出瞄准稳态，避免滞回确认期间继续给下位机 aim=1
        if (!tele_fresh && !wide_fresh) {
            aim_steady_active_ = false;
            locked_ = false;
        }

        FusionArbiterConfig arb_cfg;
        arb_cfg.detection_timeout_ms = detection_timeout_ms_.load();
        arb_cfg.coast_ms = coast_ms_.load();
        arb_cfg.hysteresis_frames = hysteresis_frames_.load();
        arb_cfg.mapping_calibrated = mapping_calibrated_.load();
        arbiter_.setConfig(arb_cfg);

        const FusionLaneInput tele_in{tele.valid, tele.valid, tele.stamp_s};
        const FusionLaneInput wide_in{wide.valid, wide.valid, wide.stamp_s};
        FusionDecision decision = arbiter_.step(now_s, tele_in, wide_in);

        // 仲裁源完成切换（过了滞回）时重置 KF 与去重状态：旧状态可能与幸存源
        // 显著分歧（映射误差/目标跳变），χ² 门会永久拒收新量测导致容错输出陈旧；
        // 重置后由当前参与源的首帧量测重新初始化。
        if (decision.changed &&
            (decision.mode == FusionMode::kDualFused ||
             decision.mode == FusionMode::kSingleTele ||
             decision.mode == FusionMode::kSingleWide)) {
            kf_x_.clear();
            kf_y_.clear();
            locked_ = false;
            aim_steady_active_ = false;
            tracking_active_ = false;  // 源切换：跟踪计时重置
            tele_last_kf_stamp_ = 0.0;
            wide_last_kf_stamp_ = 0.0;
            tele_last_kf_x_ = tele_last_kf_y_ = -1.0f;
            wide_last_kf_x_ = wide_last_kf_y_ = -1.0f;
        }

        kf_x_.predict(dt);
        kf_y_.predict(dt);

        // ── MCU 目标提示（无串口时 default_target 兜底，语义同 aim 节点）──
        int rx_target = 0;
        int rx_dart = 0;
        float rx_angle = 0.0f;
        serial_manager_.getReceivedData(rx_target, rx_dart, rx_angle);
        const bool mcu_fresh = serial_manager_.hasValidData();
        if (mcu_fresh) current_dart_id_ = clampDartId(rx_dart);
        const int enemy = mcu_fresh ? clampTargetId(rx_target) : default_target_.load();
        const int dart_id = current_dart_id_;

        // ── 量测更新 ──
        const double r_tele = kf_r_tele_.load();
        const double k_scale = wide_to_tele_scale_.load();
        const double bx = wide_to_tele_offset_x_.load();
        const double by = wide_to_tele_offset_y_.load();
        const double r_wide_mapped = KalmanFilter::mapWideVariance(kf_r_wide_.load(), k_scale);

        // 单相机主用（默认短焦角色）：直接滤波该路「自身误差」（含其自己的偏移标定），
        // 输出尊重主用相机的标定；双相机融合：滤波质心（统一到长焦帧）。
        const bool single_lane = (decision.mode == FusionMode::kSingleTele ||
                                  decision.mode == FusionMode::kSingleWide);

        // 量测去重：主循环 60Hz，检测到达可能更慢；模型模式同一推理批还会被
        // 跨帧重复发布（量测值完全相同）。同一量测重复喂 KF 会让协方差虚假收缩。
        // 只有「到达时间戳变化 且 量测值变化」才计入一次更新。
        if (decision.use_tele && tele.valid && tele.stamp_s != tele_last_kf_stamp_) {
            const double zx = single_lane ? tele.err_x : tele.center_x;
            const double zy = single_lane ? tele.err_y : tele.center_y;
            if (zx != tele_last_kf_x_ || zy != tele_last_kf_y_) {
                const auto ux = kf_x_.update(zx, r_tele);
                const auto uy = kf_y_.update(zy, r_tele);
                last_innovation_tele_ = ux.innovation;
                (void)uy;
                if (ux.accepted) {
                    tele_last_kf_stamp_ = tele.stamp_s;
                    tele_last_kf_x_ = zx;
                    tele_last_kf_y_ = zy;
                } else {
                    // 拒收≠永远忽略：真实目标跳变会被 χ² 门当野值。膨胀协方差后
                    // 下一轮重试同一量测（去重只在接受时记录），几轮内接受，避免卡死旧位置。
                    kf_x_.inflateCovariance(2.0);
                    kf_y_.inflateCovariance(2.0);
                }
            }
        }
        if (decision.use_wide && wide.valid && wide.stamp_s != wide_last_kf_stamp_) {
            const double zx = single_lane
                                  ? wide.err_x
                                  : KalmanFilter::mapWideMeasurement(wide.center_x, k_scale, bx);
            const double zy = single_lane
                                  ? wide.err_y
                                  : KalmanFilter::mapWideMeasurement(wide.center_y, k_scale, by);
            // 单相机滤波自身误差时用原生噪声；双相机映射到长焦帧后噪声 ×k²
            const double r_w = single_lane ? kf_r_wide_.load() : r_wide_mapped;
            if (zx != wide_last_kf_x_ || zy != wide_last_kf_y_) {
                const auto ux = kf_x_.update(zx, r_w);
                const auto uy = kf_y_.update(zy, r_w);
                last_innovation_wide_ = ux.innovation;
                (void)uy;
                if (ux.accepted) {
                    wide_last_kf_stamp_ = wide.stamp_s;
                    wide_last_kf_x_ = zx;
                    wide_last_kf_y_ = zy;
                } else {
                    kf_x_.inflateCovariance(2.0);
                    kf_y_.inflateCovariance(2.0);
                }
            }
        }

        double fused_x = kf_x_.initialized() ? kf_x_.x() : 0.0;
        double fused_y = kf_y_.initialized() ? kf_y_.x() : 0.0;

        // ── 瞄准判定（与 dart_aim_node 的 1505-1551 段同语义）──
        float send_err = 0.0f;
        float aim_info = 0.0f;
        const auto now_tp = std::chrono::steady_clock::now();

        if (decision.send_zero) {
            // NO_DATA：send(0, 0)，并清空 KF，恢复后从首帧量测重新起步
            aim_steady_active_ = false;
            locked_ = false;
            tracking_active_ = false;  // 目标丢失：跟踪计时重置
            kf_x_.clear();
            kf_y_.clear();
            tele_last_kf_stamp_ = 0.0;
            wide_last_kf_stamp_ = 0.0;
            tele_last_kf_x_ = tele_last_kf_y_ = -1.0f;
            wide_last_kf_x_ = wide_last_kf_y_ = -1.0f;
            last_innovation_tele_ = 0.0;
            last_innovation_wide_ = 0.0;
            send_err = 0.0f;
            aim_info = 0.0f;
            fused_x = 0.0;
            fused_y = 0.0;
        } else if (decision.hold_last_error) {
            // COASTING：保持上次误差，aim_info=0，立即解锁
            aim_steady_active_ = false;
            locked_ = false;
            send_err = last_send_err_;
            aim_info = 0.0f;
            fused_x = last_fused_x_;
            fused_y = last_fused_y_;
        } else if (kf_x_.initialized()) {
            double err_x_raw = 0.0;
            double err_y_raw = 0.0;
            bool err_valid = true;
            if (single_lane) {
                // KF 状态即主用相机自身误差（含其自己的偏移标定）
                err_x_raw = kf_x_.x();
                err_y_raw = kf_y_.x();
                // 显示坐标：误差换算回画面位置（供调试图/状态展示）
                fused_x = crop_width_.load() / 2.0 + err_x_raw;
                fused_y = crop_height_.load() / 2.0 + err_y_raw;
            } else {
                OffsetLookup lookup = snapshotOffsets();
                coord_calculator_.updateOffset(lookup, enemy, dart_id);
                const int cx = crop_width_.load() / 2 +
                               static_cast<int>(coord_calculator_.getCurrentOffsetX());
                const int cy = crop_height_.load() / 2 + static_cast<int>(offset_y_.load());
                CalcParams calc;
                calc.p_err = p_err_.load();
                calc.offset_y = offset_y_.load();
                const AimResult aim = coord_calculator_.calculate(
                    cv::Point2f(static_cast<float>(fused_x), static_cast<float>(fused_y)),
                    cv::Point(cx, cy), calc);
                err_valid = aim.valid;
                err_x_raw = aim.err_x;
                err_y_raw = aim.err_y;
            }

            if (!err_valid) {
                aim_steady_active_ = false;
                locked_ = false;
                send_err = 0.0f;
            } else {
                // ── 锁定状态机：aim_information=1 = 发射许可 + 保持指令 ──
                // 锁定后下发误差恒为 0：目标小范围移动时让下位机原地保持，不追；
                // 只有目标移动超出容差（离得远了）才解锁恢复追踪。
                // 进入：正常段 |err| < lock_enter_px 且 |KF速度| < lock_vel_px_s 持续 lock_steady_ms；
                //       连续跟踪满 aim_relax_after_ms 进放宽段（容差 lock_enter_max_px、速度门限×2，
                //       稳态误差/机械回差压不进小阈值也能最终发射）；
                // 退出：只看位置 |err| > 当前段退出阈值（小范围快速抖动不会误解锁）；
                // 速度门限只用于进入：保证还在扫向目标时不会一碰到就误判锁定；
                // NO_DATA/源切换解锁并重置跟踪计时，COASTING 短暂丢帧只解锁不重置。
                if (!tracking_active_) {
                    tracking_active_ = true;
                    track_since_ = now_tp;
                }
                const auto track_ms =
                    std::chrono::duration_cast<std::chrono::milliseconds>(now_tp - track_since_)
                        .count();
                const bool relaxed = track_ms >= aim_relax_after_ms_.load();
                if (relaxed && !locked_relaxed_) {
                    RCLCPP_INFO(get_logger(),
                                "跟踪已持续 %.1fs，进入放宽段：容差 %.0f→%.0fpx，保证最终能发射",
                                track_ms / 1000.0, lock_enter_px_.load(), lock_enter_max_px_.load());
                }
                locked_relaxed_ = relaxed;
                const double enter_th = relaxed ? lock_enter_max_px_.load() : lock_enter_px_.load();
                const double exit_th = relaxed ? lock_exit_max_px_.load() : lock_exit_px_.load();
                const double vel = kf_x_.vx();
                const double vel_th =
                    relaxed ? 2.0 * lock_vel_px_s_.load() : lock_vel_px_s_.load();
                if (!locked_) {
                    if (std::abs(err_x_raw) < enter_th && std::abs(vel) < vel_th) {
                        if (!aim_steady_active_) {
                            aim_steady_active_ = true;
                            aim_steady_since_ = now_tp;
                        }
                        const auto steady_ms =
                            std::chrono::duration_cast<std::chrono::milliseconds>(
                                now_tp - aim_steady_since_)
                                .count();
                        if (steady_ms >= lock_steady_ms_.load()) {
                            locked_ = true;
                            RCLCPP_INFO(get_logger(),
                                        "已锁定：目标稳定在容差内（误差 %.1fpx），云台保持不动，可以发射",
                                        err_x_raw);
                        }
                    } else {
                        aim_steady_active_ = false;
                    }
                } else if (std::abs(err_x_raw) > exit_th) {
                    // 退出只看位置：目标小范围动（含快速抖动）保持不追，离远了才恢复追踪
                    locked_ = false;
                    aim_steady_active_ = false;
                    RCLCPP_INFO(get_logger(),
                                "目标移动超出容差（%.1fpx > %.1fpx），解除锁定，恢复追踪",
                                std::abs(err_x_raw), exit_th);
                }
                aim_info = locked_ ? 1.0f : 0.0f;

                // 锁定期间一律下发 0（保持指令）；未锁定/已解锁时正常下发误差继续追踪
                send_err = locked_ ? 0.0f : static_cast<float>(err_x_raw * p_err_.load());
            }

            last_send_err_ = send_err;
            last_fused_x_ = fused_x;
            last_fused_y_ = fused_y;
        } else {
            // 还没有任何有效轨迹：不下发
            aim_steady_active_ = false;
            locked_ = false;
            send_err = 0.0f;
        }

        // ── 串口下发 + /fusion/tx 镜像 ──
        serial_manager_.send(send_err, aim_info);

        std_msgs::msg::Float32MultiArray tx_msg;
        tx_msg.data = {send_err, aim_info, static_cast<float>(enemy),
                       static_cast<float>(dart_id)};
        tx_pub_->publish(tx_msg);

        // ── RX 调试话题（内容变化才发，避免 30Hz 重复刷同一串 hex）──
        const std::string rx_hex = serial_manager_.getLastRxHex();
        if (!rx_hex.empty() && rx_hex != last_rx_hex_) {
            std_msgs::msg::String debug_msg;
            debug_msg.data = rx_hex;
            serial_debug_pub_->publish(debug_msg);
            last_rx_hex_ = rx_hex;
            // RX 触发的 /mcu_state 发布（另加 10Hz 定时刷新 fresh）
            publishMcuState();
        }

        // ── 调试叠加所需快照 ──
        {
            std::lock_guard<std::mutex> lock(debug_mutex_);
            debug_tele_valid_ = tele_fresh;
            debug_wide_valid_ = wide_fresh;
            debug_tele_ = {tele.center_x, tele.center_y};
            debug_wide_ = {
                static_cast<float>(KalmanFilter::mapWideMeasurement(wide.center_x, k_scale, bx)),
                static_cast<float>(KalmanFilter::mapWideMeasurement(wide.center_y, k_scale, by))};
            debug_fused_valid_ = !decision.send_zero && kf_x_.initialized();
            debug_fused_ = {static_cast<float>(fused_x), static_cast<float>(fused_y)};
            debug_center_ = {
                static_cast<float>(crop_width_.load() / 2 +
                                   static_cast<int>(coord_calculator_.getCurrentOffsetX())),
                static_cast<float>(crop_height_.load() / 2 +
                                   static_cast<int>(offset_y_.load()))};
            debug_mode_ = fusionModeToString(decision.mode);
        }

        // ── /fusion/status（融合主循环 30Hz，满足 ≤30Hz）──
        msg::DartFusionStatus status;
        status.header.stamp = now();
        status.header.frame_id = "dart_fusion";
        status.mode = fusionModeToString(decision.mode);
        status.cameras_present = cameras_present_.load();
        status.tele_fresh = tele_fresh;
        status.wide_fresh = wide_fresh;
        status.mapping_calibrated = mapping_calibrated_.load();
        status.fused_x = static_cast<float>(fused_x);
        status.fused_y = static_cast<float>(fused_y);
        status.send_err = send_err;
        status.aim_information = aim_info;
        status.pos_std =
            kf_x_.initialized() ? static_cast<float>(kf_x_.positionStd()) : 0.0f;
        status.innovation_tele = static_cast<float>(last_innovation_tele_);
        status.innovation_wide = static_cast<float>(last_innovation_wide_);
        std::string lock_note;
        if (locked_) {
            lock_note = "｜已锁定：云台保持，可发射";
        } else if (decision.mode == FusionMode::kCoasting) {
            lock_note = "｜短暂丢失，保持瞄准等待恢复";
        } else if (decision.mode != FusionMode::kNoData) {
            lock_note = locked_relaxed_ ? "｜放宽段追踪中（容差已放宽，保证最终发射）"
                                        : "｜追踪中，等待收敛";
        }
        status.detail = decision.detail + lock_note;
        status_pub_->publish(status);
    }

    OffsetLookup snapshotOffsets() const {
        OffsetLookup lookup{};
        for (int t = 0; t < 3; ++t) {
            for (int d = 0; d < 4; ++d) {
                lookup[static_cast<size_t>(t)][static_cast<size_t>(d)] =
                    offset_values_[static_cast<size_t>(t * 4 + d)].load();
            }
        }
        return lookup;
    }

    // ==================== MCU 状态 ====================
    void publishMcuState() {
        int enemy = 0;
        int dart_id = 0;
        float angle = 0.0f;
        serial_manager_.getReceivedData(enemy, dart_id, angle);

        msg::McuState state;
        state.header.stamp = now();
        state.header.frame_id = "mcu_state";
        state.enemy = clampTargetId(enemy);
        state.dart_id = clampDartId(dart_id);
        state.encoder_angle = angle;
        state.fresh = serial_manager_.hasValidData();
        mcu_pub_->publish(state);
    }

    // ==================== 相机清点与模式管理 ====================
    struct CameraScan {
        bool tele = false;
        bool wide = false;
    };

    CameraScan scanCameras() {
        CameraScan result;
        std::string tele_serial;
        std::string wide_serial;
        {
            std::lock_guard<std::mutex> lock(serial_cfg_mutex_);
            tele_serial = tele_serial_;
            wide_serial = wide_serial_;
        }

        namespace fs = std::filesystem;
        std::error_code ec;
        const fs::path root("/sys/bus/usb/devices");
        fs::directory_iterator it(root, ec);
        const fs::directory_iterator end;
        // 目录不存在/权限变化时直接返回"未清点到"，不抛异常、不影响融合主循环
        for (; !ec && it != end; it.increment(ec)) {
            const std::string name = it->path().filename().string();
            // 跳过 USB interface（1-1:1.0 之类），只处理设备目录
            if (name.find(':') != std::string::npos) continue;

            const std::string vid = toLowerAscii(readSysfsText(it->path() / "idVendor"));
            const std::string pid = toLowerAscii(readSysfsText(it->path() / "idProduct"));
            if (vid != "2bdf" || pid != "0001") continue;

            // 逻辑断开（authorized=0，软件拔线/USB 守护）时 sysfs 目录仍在，
            // 但设备已不可用，必须按「未清点到」处理；物理拔出则目录消失天然不计。
            const std::string authorized = readSysfsText(it->path() / "authorized");
            if (!authorized.empty() && authorized != "1") continue;

            const std::string serial = readSysfsText(it->path() / "serial");
            if (serial.empty()) continue;
            if (serial == tele_serial) result.tele = true;
            if (serial == wide_serial) result.wide = true;
        }
        return result;
    }

    void inventoryTimer() {
        const CameraScan scan = scanCameras();
        tele_present_.store(scan.tele);
        wide_present_.store(scan.wide);
        const int mask = (scan.tele ? 1 : 0) | (scan.wide ? 2 : 0);
        cameras_present_.store((scan.tele ? 1 : 0) + (scan.wide ? 1 : 0));

        const double now_s = steadyNowSeconds();
        if (mask != pending_camera_mask_) {
            pending_camera_mask_ = mask;
            pending_camera_since_s_ = now_s;
            return;
        }
        // debounce 2s：热插拔/枚举抖动期间不切模式
        if (now_s - pending_camera_since_s_ < 2.0) return;
        if (mask == applied_camera_mask_) return;

        applied_camera_mask_ = mask;
        applyCameraMode(mask);
    }

    void applyCameraMode(int mask) {
        if (mask == 3) {
            RCLCPP_INFO(get_logger(), "相机清点=2，长焦 aim 切回模型模式");
            setNodeUseModel("/dart_aim_node", true);
        } else if (mask == 1) {
            RCLCPP_INFO(get_logger(), "相机清点=1（仅长焦），长焦 aim 切 HSV 色块优先");
            setNodeUseModel("/dart_aim_node", false);
        } else if (mask == 2) {
            RCLCPP_INFO(get_logger(), "相机清点=1（仅宽焦），宽焦 aim 切 HSV 色块优先");
            setNodeUseModel("/dart_aim_wide", false);
        } else {
            RCLCPP_WARN(get_logger(), "相机清点=0，保持现有模式不动作");
        }
    }

    void setNodeUseModel(const std::string& node_name, bool use_model) {
        rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr client =
            (node_name == "/dart_aim_node") ? tele_param_client_ : wide_param_client_;
        if (!client) return;

        auto request = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
        rcl_interfaces::msg::Parameter param;
        param.name = "use_model";
        param.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_BOOL;
        param.value.bool_value = use_model;
        request->parameters.push_back(param);

        if (!client->service_is_ready()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "服务 %s 未就绪，use_model=%s 请求跳过（不崩溃，等下次清点变化）",
                                 node_name.c_str(), use_model ? "true" : "false");
            return;
        }

        client->async_send_request(
            request,
            [this, node_name, use_model](
                rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedFuture future) {
                auto response = future.get();
                if (!response) {
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                         "%s use_model 切换无响应", node_name.c_str());
                    return;
                }
                if (response->results.empty() || !response->results[0].successful) {
                    const std::string reason =
                        response->results.empty() ? "空结果" : response->results[0].reason;
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                         "%s use_model=%s 切换失败: %s", node_name.c_str(),
                                         use_model ? "true" : "false", reason.c_str());
                    return;
                }
                RCLCPP_INFO(get_logger(), "%s use_model=%s 切换成功", node_name.c_str(),
                            use_model ? "true" : "false");
            });
    }

    // ==================== 调试图 ====================
    void enableDebugImage() {
        if (!debug_image_pub_) {
            debug_image_pub_ =
                create_publisher<sensor_msgs::msg::CompressedImage>("fusion/debug_image", 10);
        }
        if (!image_sub_) {
            image_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
                debug_image_topic_, rclcpp::QoS(rclcpp::SensorDataQoS().keep_last(1)),
                [this](sensor_msgs::msg::CompressedImage::SharedPtr m) { onDebugImage(std::move(m)); });
        }
    }

    void onDebugImage(sensor_msgs::msg::CompressedImage::SharedPtr msg) {
        if (!publish_debug_image_.load()) return;
        // 无订阅者不解码不编码：省 CPU 与带宽（foxglove 没开面板时零开销）
        if (debug_image_pub_->get_subscription_count() == 0) return;

        const double now_s = steadyNowSeconds();
        const double min_interval = 1.0 / static_cast<double>(debug_max_fps_.load());
        if (now_s - last_debug_time_s_ < min_interval) return;
        last_debug_time_s_ = now_s;

        cv::Mat image = cv::imdecode(msg->data, cv::IMREAD_COLOR);
        if (image.empty()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "融合调试图 JPEG 解码失败，丢帧");
            return;
        }

        bool tele_valid = false;
        bool wide_valid = false;
        bool fused_valid = false;
        cv::Point2f tele_pt;
        cv::Point2f wide_pt;
        cv::Point2f fused_pt;
        cv::Point2f center_pt;
        const char* mode = "NO_DATA";
        {
            std::lock_guard<std::mutex> lock(debug_mutex_);
            tele_valid = debug_tele_valid_;
            wide_valid = debug_wide_valid_;
            fused_valid = debug_fused_valid_;
            tele_pt = debug_tele_;
            wide_pt = debug_wide_;
            fused_pt = debug_fused_;
            center_pt = debug_center_;
            mode = debug_mode_;
        }

        // 十字中心（瞄准中心）
        cv::drawMarker(image, center_pt, cv::Scalar(255, 0, 0), cv::MARKER_CROSS, 20, 2);
        if (tele_valid) {
            // 长焦源点：蓝
            cv::circle(image, tele_pt, 5, cv::Scalar(255, 0, 0), 2);
        }
        if (wide_valid) {
            // 宽焦映射点：黄
            cv::circle(image, wide_pt, 5, cv::Scalar(0, 255, 255), 2);
        }
        if (fused_valid) {
            // 融合点：绿
            cv::circle(image, fused_pt, 7, cv::Scalar(0, 255, 0), 2);
        }
        cv::putText(image, mode, cv::Point(12, 32), cv::FONT_HERSHEY_SIMPLEX, 0.9,
                    cv::Scalar(0, 255, 0), 2, cv::LINE_AA);

        std::vector<uchar> buffer;
        const std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, 80};
        if (!cv::imencode(".jpg", image, buffer, params)) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "融合调试图 JPEG 编码失败");
            return;
        }

        sensor_msgs::msg::CompressedImage out;
        out.header = msg->header;
        out.format = "jpeg";
        out.data = std::move(buffer);
        debug_image_pub_->publish(out);
    }

    // ==================== 心跳 ====================
    void publishHeartbeat() {
        std_msgs::msg::Header h;
        h.stamp = now();
        h.frame_id = "dart_fusion";
        heartbeat_pub_->publish(h);
    }

    // ==================== 成员变量 ====================
    SerialManager serial_manager_;
    CoordinateCalculator coord_calculator_;
    KalmanFilter kf_x_{50.0, 9.0};
    KalmanFilter kf_y_{50.0, 9.0};
    FusionArbiter arbiter_;

    // 检测快照
    mutable std::mutex detection_mutex_;
    LaneSnapshot tele_latest_;
    LaneSnapshot wide_latest_;

    // 调试图快照
    std::mutex debug_mutex_;
    bool debug_tele_valid_ = false;
    bool debug_wide_valid_ = false;
    bool debug_fused_valid_ = false;
    cv::Point2f debug_tele_{};
    cv::Point2f debug_wide_{};
    cv::Point2f debug_fused_{};
    cv::Point2f debug_center_{};
    const char* debug_mode_ = "NO_DATA";

    // ROS 接口
    rclcpp::Subscription<msg::DartDetection>::SharedPtr tele_sub_;
    rclcpp::Subscription<msg::DartDetection>::SharedPtr wide_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr image_sub_;
    rclcpp::Publisher<msg::McuState>::SharedPtr mcu_pub_;
    rclcpp::Publisher<msg::DartFusionStatus>::SharedPtr status_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr tx_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr serial_debug_pub_;
    rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr debug_image_pub_;
    rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr heartbeat_pub_;
    rclcpp::TimerBase::SharedPtr fusion_timer_;
    rclcpp::TimerBase::SharedPtr mcu_timer_;
    rclcpp::TimerBase::SharedPtr inventory_timer_;
    rclcpp::TimerBase::SharedPtr heartbeat_timer_;
    rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr tele_param_client_;
    rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr wide_param_client_;
    OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

    // 参数（运行期热更新用原子量；字符串配置只在执行器线程读写，另加锁防未来多线程）
    std::string usart_port_;
    std::atomic<int> bound_rate_{115200};
    std::atomic<int> serial_rx_timeout_ms_{3000};
    std::atomic<double> p_err_{8.0};
    std::atomic<double> offset_y_{0.0};
    std::array<std::atomic<double>, 12> offset_values_{};
    std::atomic<int> detection_timeout_ms_{300};
    std::atomic<int> coast_ms_{500};
    std::atomic<int> hysteresis_frames_{3};
    std::atomic<double> wide_to_tele_scale_{40.0 / 12.0};
    std::atomic<double> wide_to_tele_offset_x_{0.0};
    std::atomic<double> wide_to_tele_offset_y_{0.0};
    std::atomic<bool> mapping_calibrated_{false};
    std::atomic<double> kf_q_x_{200.0};
    std::atomic<double> kf_q_y_{5.0};
    std::atomic<double> kf_r_tele_{4.0};
    std::atomic<double> kf_r_wide_{4.0};
    std::atomic<double> gate_chi2_{9.0};
    std::atomic<double> lock_enter_px_{5.0};
    std::atomic<double> lock_exit_px_{9.0};
    std::atomic<double> lock_vel_px_s_{80.0};
    std::atomic<int> lock_steady_ms_{200};
    std::atomic<int> aim_relax_after_ms_{2500};
    std::atomic<double> lock_enter_max_px_{12.0};
    std::atomic<double> lock_exit_max_px_{18.0};
    std::atomic<int> default_target_{2};
    std::atomic<int> debug_max_fps_{10};
    std::atomic<bool> publish_debug_image_{false};
    std::string debug_image_topic_;
    std::atomic<int> crop_width_{1280};
    std::atomic<int> crop_height_{720};
    std::mutex serial_cfg_mutex_;
    std::string tele_serial_;
    std::string wide_serial_;

    // 运行状态
    double last_kf_time_s_ = 0.0;
    bool locked_ = false;  // 锁定状态机输出（aim_information=1）
    bool locked_relaxed_ = false;  // 当前是否处于放宽段（调试状态用）
    bool tracking_active_ = false;  // 连续跟踪计时（放宽段依据，丢失/源切换重置）
    std::chrono::steady_clock::time_point track_since_{};
    bool aim_steady_active_ = false;
    std::chrono::steady_clock::time_point aim_steady_since_{};
    int current_dart_id_ = 0;
    double last_innovation_tele_ = 0.0;
    double last_innovation_wide_ = 0.0;
    // KF 量测去重：上次计入更新的到达时间戳与质心（见 fusionLoop 注释）
    double tele_last_kf_stamp_ = 0.0;
    float tele_last_kf_x_ = -1.0f;
    float tele_last_kf_y_ = -1.0f;
    double wide_last_kf_stamp_ = 0.0;
    float wide_last_kf_x_ = -1.0f;
    float wide_last_kf_y_ = -1.0f;
    double last_fused_x_ = 0.0;
    double last_fused_y_ = 0.0;
    float last_send_err_ = 0.0f;
    std::string last_rx_hex_;
    double last_debug_time_s_ = 0.0;

    // 相机清点
    std::atomic<int> cameras_present_{0};
    std::atomic<bool> tele_present_{false};
    std::atomic<bool> wide_present_{false};
    int pending_camera_mask_ = -1;
    int applied_camera_mask_ = -1;
    double pending_camera_since_s_ = 0.0;
};

}  // namespace yq_dart_aim

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<yq_dart_aim::DartFusionNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}