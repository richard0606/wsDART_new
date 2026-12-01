#include "yq_dart_aim/serial_manager.hpp"
#include "yq_dart_aim/common/constants.hpp"
#include <termios.h>
#include <fcntl.h>
#include <unistd.h>
#include <poll.h>
#include <dirent.h>
#include <limits.h>
#include <climits>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <algorithm>
#include <cstdio>

namespace yq_dart_aim {

bool sameDevicePath(const std::string& a, const std::string& b) {
    if (a.empty() || b.empty()) return false;
    if (a == b) return true;

    char ra[PATH_MAX] = {0};
    char rb[PATH_MAX] = {0};
    const bool oka = realpath(a.c_str(), ra) != nullptr;
    const bool okb = realpath(b.c_str(), rb) != nullptr;
    if (oka && okb) return std::string(ra) == std::string(rb);

    auto base = [](const std::string& p) {
        const size_t slash = p.find_last_of('/');
        return (slash == std::string::npos) ? p : p.substr(slash + 1);
    };
    if (base(a) == base(b)) return true;

    // realpath 至少一边失败（设备没插上）：如果是软链接，比链接目标
    auto linkTarget = [](const std::string& p, std::string* out) {
        char buf[PATH_MAX] = {0};
        const ssize_t n = readlink(p.c_str(), buf, sizeof(buf) - 1);
        if (n <= 0) return false;
        *out = std::string(buf, static_cast<size_t>(n));
        return true;
    };
    std::string target;
    if (!oka && linkTarget(a, &target) && base(target) == base(b)) return true;
    if (!okb && linkTarget(b, &target) && base(target) == base(a)) return true;
    return false;
}

namespace {

speed_t baudToSpeed(int baud) {
    switch (baud) {
        case 0: return B0;
        case 9600: return B9600;
        case 19200: return B19200;
        case 38400: return B38400;
#ifdef B57600
        case 57600: return B57600;
#endif
#ifdef B115200
        case 115200: return B115200;
#endif
#ifdef B230400
        case 230400: return B230400;
#endif
#ifdef B460800
        case 460800: return B460800;
#endif
#ifdef B921600
        case 921600: return B921600;
#endif
        default:
#ifdef B115200
            return B115200;
#else
            return B9600;
#endif
    }
}

}  // namespace

SerialManager::SerialManager() = default;

void SerialManager::setLogCallback(LogCallback callback) {
    log_callback_ = std::move(callback);
}

void SerialManager::log(LogLevel level, const std::string& message) {
    if (log_callback_) {
        log_callback_(level, message);
    }
}

SerialManager::~SerialManager() {
    stopMonitoring();
    std::lock_guard<std::mutex> lock(mutex_);
    closeAllLocked();
    serial_ports_.clear();
}

void SerialManager::initialize(const std::string& port, int baud_rate) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        closeAllLocked();
    }
    configured_port_ = port;
    baud_rate_ = baud_rate;
}

void SerialManager::setRxTimeoutMs(int ms) {
    rx_timeout_ms_ = std::max(100, ms);
}

void SerialManager::setEnabled(bool enabled) {
    enabled_.store(enabled);
    if (!enabled) {
        std::lock_guard<std::mutex> lock(mutex_);
        closeAllLocked();
    }
}

bool SerialManager::isEnabled() const {
    return enabled_.load();
}

void SerialManager::setExcludedPort(const std::string& path) {
    std::lock_guard<std::mutex> lock(mutex_);
    excluded_port_ = path;
}

void SerialManager::startMonitoring() {
    if (monitor_thread_.joinable() || read_thread_.joinable() || tx_thread_.joinable()) return;

    stop_.store(false);

    // 先尝试打开配置的串口
    {
        std::lock_guard<std::mutex> lock(mutex_);
        openPort(configured_port_);
    }

    // 串口监控线程（超时告警 + 自动重连）
    monitor_thread_ = std::thread([this]() {
        bool timeout_warned = false;
        while (!stop_.load()) {
            if (enabled_.load()) {
                auto now = std::chrono::steady_clock::now();
                bool has_open_port = false;
                bool any_timed_out = false;
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    for (auto& kv : serial_ports_) {
                        if (kv.second.fd < 0) continue;
                        has_open_port = true;
                        const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
                            now - kv.second.last_rx_time).count();
                        // 超时只告警、不关端口：低频下位机（只在状态变化时发包）不该被反复
                        // close/open + tcflush 丢数据。真正的设备拔出由读线程按 EIO/ENODEV 处理。
                        if (elapsed > rx_timeout_ms_) any_timed_out = true;
                    }
                }
                if (any_timed_out && !timeout_warned) {
                    log(LogLevel::WARN, "串口超过 " + std::to_string(rx_timeout_ms_) +
                                        "ms 没有收到下位机数据（检查 MCU 是否上电/接线）");
                    timeout_warned = true;
                } else if (!any_timed_out) {
                    timeout_warned = false;
                }
                if (!has_open_port) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    // 先按配置的端口重开（usart_port 可能是 /dev/ttyS1 这类不在 ACM 扫描里的口；
                    // 以前只扫 ttyACM*，改端口/波特率后 initialize() 关了口就再也开不回来），
                    // 失败再按 /dev/ttyACM* 自动扫描（排除调参口，见 openPort）
                    if (!configured_port_.empty() && openPort(configured_port_)) {
                        log(LogLevel::INFO, "串口已连接: " + configured_port_);
                    } else {
                        for (const auto& port_path : scanAvailableACMPorts()) {
                            if (openPort(port_path)) {
                                log(LogLevel::INFO, "串口已连接: " + port_path);
                                break;
                            }
                        }
                    }
                }
            }
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }
    });

    // 串口读取线程
    read_thread_ = std::thread([this]() {
        uint8_t buf[256];
        while (!stop_.load()) {
            std::vector<std::string> to_close;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                for (auto& kv : serial_ports_) {
                    SerialPortState& port = kv.second;
                    if (port.fd < 0) continue;
                    // 先探测可读性再读：VMIN=1/VTIME=10 时 VTIME 只在收到首字节后才开始计时，
                    // 对端静默时 read() 会无限期阻塞，而这里持着 mutex_，
                    // 会导致 send()/getReceivedData()/超时线程全部卡死
                    struct pollfd pfd{};
                    pfd.fd = port.fd;
                    pfd.events = POLLIN;
                    const int pr = poll(&pfd, 1, 0);
                    if (pr < 0) {
                        to_close.push_back(kv.first);
                        continue;
                    }
                    if (pr == 0) continue;
                    if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
                        // 设备被拔出（USB-Serial 拔线常见 POLLHUP）：关掉让监控线程重扫
                        to_close.push_back(kv.first);
                        continue;
                    }
                    if (!(pfd.revents & POLLIN)) continue;
                    // poll 已确认有数据，read 不会阻塞
                    const ssize_t n = read(port.fd, buf, sizeof(buf));
                    if (n > 0) {
                        // 记录 hex 串用于调试（每字节 3 字符 "XX "，末尾需留 NUL）
                        char hex_str[3 * 256 + 1];
                        int offset = 0;
                        for (ssize_t i = 0; i < n && i < 256; ++i) {
                            offset += snprintf(hex_str + offset, sizeof(hex_str) - offset, "%02X ", buf[i]);
                        }
                        hex_str[offset] = '\0';
                        last_rx_hex_ = hex_str;

                        for (ssize_t i = 0; i < n; i++) {
                            port.rx_buffer.push_back(buf[i]);
                        }
                        const auto st = serial_protocol::parseVisionStream(
                            port.rx_buffer, current_target_, current_dart_id_, current_encoder_angle_);
                        if (st.packets > 0) {
                            ever_received_ = true;
                            last_packet_time_ = std::chrono::steady_clock::now();
                        }
                        if (st.bad_checksum > 0 || st.bad_tail > 0 || st.out_of_range > 0) {
                            char msg[192];
                            snprintf(msg, sizeof(msg),
                                     "串口 %s: 校验错 %d 尾错 %d 越界 %d（已重同步/丢弃）",
                                     kv.first.c_str(), st.bad_checksum, st.bad_tail, st.out_of_range);
                            log(LogLevel::WARN, msg);
                        }
                        port.last_rx_time = std::chrono::steady_clock::now();
                    } else if (n < 0) {
                        if (errno == EAGAIN || errno == EWOULDBLOCK) continue;
                        if (errno == EIO || errno == ENODEV || errno == EBADF) {
                            to_close.push_back(kv.first);
                        }
                    }
                }
            }
            for (const auto& path : to_close) {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    closePortLocked(path);
                }
                log(LogLevel::WARN, "串口已断开: " + path + "（1s 后自动重扫）");
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    });

    // 发送线程：把 send() 放进来的最新帧写到所有端口（非阻塞，不占执行器线程）
    tx_thread_ = std::thread([this]() { txThread(); });
}

void SerialManager::txThread() {
    while (!stop_.load()) {
        uint64_t seq = 0;
        std::array<uint8_t, serial_protocol::kTxFrameLen> frame{};
        {
            std::lock_guard<std::mutex> lock(tx_mutex_);
            if (tx_seq_ != tx_done_seq_) {
                seq = tx_seq_;
                frame = tx_frame_;
            }
        }
        if (seq == 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }

        if (enabled_.load()) {
            std::lock_guard<std::mutex> lock(mutex_);
            for (auto& kv : serial_ports_) {
                if (kv.second.fd < 0) continue;
                size_t written = 0;
                while (written < frame.size()) {
                    const ssize_t w = write(kv.second.fd, frame.data() + written, frame.size() - written);
                    if (w > 0) {
                        written += static_cast<size_t>(w);
                        continue;
                    }
                    if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                        // 内核发送缓冲满：下一帧马上就来，丢掉这一帧的剩余部分即可
                        log(LogLevel::DEBUG, "uart tx busy on " + kv.first + ", frame dropped");
                    } else {
                        log(LogLevel::DEBUG, "uart write failed on " + kv.first);
                    }
                    break;
                }
            }
        }
        std::lock_guard<std::mutex> lock(tx_mutex_);
        tx_done_seq_ = seq;
    }
}

void SerialManager::stopMonitoring() {
    stop_.store(true);
    if (monitor_thread_.joinable()) monitor_thread_.join();
    if (read_thread_.joinable()) read_thread_.join();
    if (tx_thread_.joinable()) tx_thread_.join();
    std::lock_guard<std::mutex> lock(mutex_);
    closeAllLocked();
}

void SerialManager::send(float err_pix, float aim_information) {
    if (!enabled_.load()) return;
    const auto frame = serial_protocol::encodeAimFrame(err_pix, aim_information);
    std::lock_guard<std::mutex> lock(tx_mutex_);
    tx_frame_ = frame;
    ++tx_seq_;
}

bool SerialManager::getReceivedData(int& target, int& dart_id, float& encoder_angle) {
    std::lock_guard<std::mutex> lock(mutex_);
    target = current_target_;
    dart_id = current_dart_id_;
    encoder_angle = current_encoder_angle_;
    return true;
}

bool SerialManager::hasValidData() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!ever_received_) return false;
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - last_packet_time_).count();
    return elapsed < SERIAL_STALE_MS;
}

bool SerialManager::isConnected() const {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& kv : serial_ports_) {
        if (kv.second.fd >= 0) return true;
    }
    return false;
}

std::string SerialManager::getLastRxHex() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_rx_hex_;
}

bool SerialManager::openPort(const std::string& path) {
    auto it = serial_ports_.find(path);
    if (it != serial_ports_.end() && it->second.fd >= 0) return true;

    // 调参口绝不能当下位机口用（详见 setExcludedPort 的说明）。
    // 软链接/别名也要比，否则 /dev/serial/by-id/... 仍会绕过字面比较。
    if (!excluded_port_.empty() && sameDevicePath(path, excluded_port_)) {
        return false;
    }

    // O_NONBLOCK：read 由 poll 驱动，write 永不阻塞（以前用 O_SYNC，每帧 write 要等
    // 物理发送完成，19 字节 @115200 ≈ 1.6ms，而且是在持锁 + 执行器线程上等）
    int fd = open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) return false;

    struct termios tty{};
    if (tcgetattr(fd, &tty) != 0) {
        close(fd);
        return false;
    }

    cfmakeraw(&tty);
    tty.c_cflag |= (CLOCAL | CREAD);
    speed_t speed = baudToSpeed(baud_rate_);
    cfsetospeed(&tty, speed);
    cfsetispeed(&tty, speed);
    tty.c_cc[VMIN] = 1;
    tty.c_cc[VTIME] = 10;
    tcflush(fd, TCIOFLUSH);

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        close(fd);
        return false;
    }

    SerialPortState state;
    state.fd = fd;
    state.active = true;
    state.last_rx_time = std::chrono::steady_clock::now();
    serial_ports_[path] = state;
    return true;
}

void SerialManager::closePortLocked(const std::string& path) {
    auto it = serial_ports_.find(path);
    if (it != serial_ports_.end() && it->second.fd >= 0) {
        close(it->second.fd);
        it->second.fd = -1;
        it->second.active = false;
        it->second.rx_buffer.clear();
    }
}

void SerialManager::closeAllLocked() {
    for (auto& kv : serial_ports_) {
        if (kv.second.fd >= 0) {
            close(kv.second.fd);
            kv.second.fd = -1;
            kv.second.active = false;
            kv.second.rx_buffer.clear();
        }
    }
}

std::vector<std::string> SerialManager::scanAvailableACMPorts() {
    std::vector<std::string> result;
    DIR* dir = opendir("/dev");
    if (!dir) return result;
    struct dirent* entry;
    while ((entry = readdir(dir)) != nullptr) {
        if (strncmp(entry->d_name, "ttyACM", 6) == 0) {
            result.push_back(std::string("/dev/") + entry->d_name);
        }
    }
    closedir(dir);
    std::sort(result.begin(), result.end());
    return result;
}

}  // namespace yq_dart_aim
