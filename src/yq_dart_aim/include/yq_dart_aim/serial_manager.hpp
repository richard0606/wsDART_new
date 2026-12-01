#pragma once

#include <string>
#include <map>
#include <vector>
#include <thread>
#include <mutex>
#include <atomic>
#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include "common/types.hpp"
#include "serial_protocol.hpp"

namespace yq_dart_aim {

// 串口端口运行时状态（受 SerialManager::mutex_ 保护）
struct SerialPortState {
    int fd = -1;
    std::vector<uint8_t> rx_buffer;
    std::chrono::steady_clock::time_point last_rx_time;
    bool active = false;
};

// 日志级别
enum class LogLevel {
    DEBUG,
    INFO,
    WARN,
    ERROR
};

// 两个路径是否指向同一个设备。宁可误判成"是"（少开一个口）也不要误判成"不是"
// （把调参口当下位机口用，往里写二进制协议）。
// 比较顺序：字面相同 -> realpath 相同 -> 软链接目标 -> base 名相同。
// 公开出来给 dart_aim_node 做 tune_port/usart_port 防呆，避免两处各写一份。
bool sameDevicePath(const std::string& a, const std::string& b);

class SerialManager {
public:
    using LogCallback = std::function<void(LogLevel level, const std::string& message)>;

    SerialManager();
    ~SerialManager();

    // 配置端口与波特率。会先关闭所有已打开的端口，保证新波特率真正生效
    // （以前 stopMonitoring 不关端口，openPort 见 fd>=0 直接返回，改波特率等于没改）。
    void initialize(const std::string& port, int baud_rate);

    // 多久没收到数据算"超时"（只告警，不关端口；默认见 SERIAL_RX_TIMEOUT_DEFAULT_MS）
    void setRxTimeoutMs(int ms);

    void setLogCallback(LogCallback callback);

    // 发送瞄准数据。非阻塞：组帧后放入单槽，由发送线程写到所有已打开端口。
    void send(float err_pix, float aim_information);

    // 获取接收到的数据（线程安全）。返回值恒为 true，保留是为了不改调用方。
    bool getReceivedData(int& target, int& dart_id, float& encoder_angle);

    // 最近 SERIAL_STALE_MS 内收到过校验通过的包：可以信任 getReceivedData 的目标提示。
    // 下位机断开后它会变 false，调用方据此决定是否沿用 enemy 提示。
    bool hasValidData() const;

    // 至少有一个端口处于打开状态
    bool isConnected() const;

    // 启用/禁用串口
    void setEnabled(bool enabled);
    bool isEnabled() const;

    // 启动/停止监控线程（监控 = 读 + 发送 + 超时告警/自动重连）。
    // stopMonitoring 会关闭全部端口。
    void startMonitoring();
    void stopMonitoring();

    // 排除掉不属于下位机的设备（自动重连扫描时要跳过）。
    // 调参用的 USB-TTL 也是 /dev/ttyACM*，如果被当成下位机口打开，
    // send() 就会把 19 字节的二进制视觉协议写进调参通道，
    // 而 tune.py 在那边按行读 ASCII —— 两边都会花掉。
    void setExcludedPort(const std::string& path);

    // 获取最近一次读到的原始字节 hex（每字节 "XX "），给 /serial_debug 用
    std::string getLastRxHex() const;

private:
    void log(LogLevel level, const std::string& message);
    void monitorThread();
    void readThread();
    void txThread();
    bool openPort(const std::string& path);      // 调用方需持有 mutex_
    void closePortLocked(const std::string& path);
    void closeAllLocked();
    std::vector<std::string> scanAvailableACMPorts();

    std::map<std::string, SerialPortState> serial_ports_;
    mutable std::mutex mutex_;
    std::atomic<bool> enabled_{true};
    std::atomic<bool> stop_{false};
    std::thread monitor_thread_;
    std::thread read_thread_;
    std::thread tx_thread_;

    // 接收到的数据（受 mutex_ 保护）
    int current_target_ = 0;
    int current_dart_id_ = 0;
    float current_encoder_angle_ = 0.0f;
    std::string last_rx_hex_;
    std::chrono::steady_clock::time_point last_packet_time_{};
    bool ever_received_ = false;

    std::string configured_port_;
    int baud_rate_ = 115200;
    int rx_timeout_ms_ = SERIAL_RX_TIMEOUT_DEFAULT_MS;
    // 自动重连时要跳过的设备（调参口），见 setExcludedPort
    std::string excluded_port_;

    // 发送：单槽"最新帧"，send() 覆盖，tx 线程取出写到所有端口
    std::mutex tx_mutex_;
    std::array<uint8_t, serial_protocol::kTxFrameLen> tx_frame_{};
    uint64_t tx_seq_ = 0;        // 每次 send() +1
    uint64_t tx_done_seq_ = 0;   // tx 线程已写出的序号

    // 日志回调
    LogCallback log_callback_;
};

}  // namespace yq_dart_aim
