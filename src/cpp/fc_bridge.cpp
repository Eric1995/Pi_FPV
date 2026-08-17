// fc_bridge.cpp - 飞控交互类实现
// 串口 MAVLink 双向透传: 下行原样写串口, 上行读串口交给回调。无串口时降级(状态上报关闭)。
#include "fc_bridge.hpp"
#include <thread>
#include <atomic>
#include <chrono>
#include <cstring>
#include <cerrno>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <iostream>

namespace {

class FcBridgeImpl : public FcBridge {
public:
    ~FcBridgeImpl() override { stop(); }

    // 打开并配置串口(波特率映射到 termios)
    bool init(const std::string& device, uint32_t baudrate) override {
        device_ = device;
        baudrate_ = baudrate;
        fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) {
            std::cout << "[fc_bridge] " << device << " open failed: " << std::strerror(errno) << std::endl;
            uart_enabled_ = false;
            return true;   // 无串口也继续, 状态上报串口关闭
        }
        if (!setupTermios()) {
            ::close(fd_);
            fd_ = -1;
            uart_enabled_ = false;
            return true;
        }
        uart_enabled_ = true;
        return true;
    }

    void start() override {
        if (running_.exchange(true)) return;
        if (fd_ >= 0) rx_thread_ = std::thread([this] { rxLoop(); });
    }

    void stop() override {
        if (!running_.exchange(false)) return;
        if (fd_ >= 0) { ::close(fd_); fd_ = -1; }   // 唤醒 read
        if (rx_thread_.joinable()) rx_thread_.join();
    }

    // 下行: 地面端 -> 飞控, 原样写串口(即时, 低延迟)
    void sendToFlightCtrl(const uint8_t* data, size_t len) override {
        if (fd_ >= 0 && data && len) {
            const ssize_t r = ::write(fd_, data, len);
            if (r > 0) tx_count_ += (uint32_t)r;
        }
    }

    void setMavlinkTxCallback(MavlinkTxCallback cb) override { cb_ = std::move(cb); }

    Status status() const override {
        Status s;
        s.uart_enabled = uart_enabled_;
        return s;
    }
private:
    // 串口 8N1 raw 模式 + 波特率
    bool setupTermios() {
        termios tio{};
        if (tcgetattr(fd_, &tio) < 0) return false;
        cfmakeraw(&tio);
        speed_t baud;
        switch (baudrate_) {
            case 9600:   baud = B9600;   break;
            case 57600:  baud = B57600;  break;
            case 115200: baud = B115200; break;
            default:     baud = B115200; break;
        }
        cfsetispeed(&tio, baud);
        cfsetospeed(&tio, baud);
        return tcsetattr(fd_, TCSANOW, &tio) == 0;
    }

    // 上行读线程: 串口 -> MAVLink 回调(原样透传)
    void rxLoop() {
        uint8_t buf[1024];
        while (running_.load()) {
            const ssize_t n = ::read(fd_, buf, sizeof(buf));
            if (n > 0) {
                if (cb_) cb_(buf, (size_t)n);
            } else if (n < 0 && errno == EAGAIN) {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            } else {
                break;   // EOF / 错误
            }
        }
    }

    std::string device_;
    uint32_t baudrate_ = 115200;
    int fd_ = -1;
    std::atomic<bool> running_{false};
    std::thread rx_thread_;
    std::atomic<bool> uart_enabled_{false};
    std::atomic<uint32_t> tx_count_{0};
    MavlinkTxCallback cb_;
};

} // namespace

std::unique_ptr<FcBridge> createFcBridge() { return std::make_unique<FcBridgeImpl>(); }
