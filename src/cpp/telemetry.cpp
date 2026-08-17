// telemetry.cpp - 遥测类实现
// 聚合各模块状态 + 周期采样系统信息(CPU/温度/内存), 强制周期产出遥测帧。
// 无硬件依赖: 系统信息从 /proc /sys 读取(标准 Linux 接口)。
#include "telemetry.hpp"
#include <thread>
#include <mutex>
#include <condition_variable>
#include <chrono>
#include <fstream>
#include <atomic>

namespace {

// 读取文件中的第一个无符号整数; 失败返回默认值
uint64_t readFirstU64(const std::string& path, uint64_t def = 0) {
    std::ifstream in(path);
    if (!in) return def;
    uint64_t v = 0;
    in >> v;
    return v;
}

// 读取 /proc/stat 中 cpu 行的忙/总时间(用于计算 CPU 占用率)
struct CpuSample {
    uint64_t idle = 0;
    uint64_t total = 0;
};
CpuSample readCpuSample() {
    CpuSample s;
    std::ifstream in("/proc/stat");
    std::string tag;
    if (in >> tag && tag == "cpu") {
        uint64_t u, n, sys, idle, io, irq, sirq;
        in >> u >> n >> sys >> idle >> io >> irq >> sirq;
        s.idle = idle + io;
        s.total = u + n + sys + idle + io + irq + sirq;
    }
    return s;
}
class TelemetryImpl : public Telemetry {
public:
    TelemetryImpl() { frame_.ver = kTelemVer; }

    bool start(uint32_t interval_ms) override {
        if (running_.exchange(true)) return false;
        interval_ms_ = interval_ms;
        thread_ = std::thread([this] { loop(); });
        return true;
    }

    void stop() override {
        if (!running_.exchange(false)) return;
        cv_.notify_all();
        if (thread_.joinable()) thread_.join();
    }

    // 各模块状态上报(原子快照)
    void updateCamera(uint8_t fps, uint32_t exposure_us, float gain, int16_t temp_c) override {
        std::lock_guard<std::mutex> lk(mtx_);
        frame_.cam_fps = fps;
        frame_.cam_exposure_us = exposure_us;
        frame_.cam_gain = gain;
        frame_.cam_temp_c = temp_c;
    }

    void updateEncoder(size_t index, uint32_t bitrate, uint32_t curr_bitrate,
                       uint8_t fps, uint32_t dropped, bool enabled) override {
        std::lock_guard<std::mutex> lk(mtx_);
        if (index == 0) {   // 图传路
            frame_.enc_lo_fps = fps;
            frame_.enc_lo_bitrate = bitrate;
            frame_.enc_lo_curr_bitrate = curr_bitrate;
            frame_.enc_lo_dropped = dropped;
        } else {            // 存储路
            frame_.enc_hi_enabled = enabled ? 1 : 0;
            frame_.enc_hi_fps = fps;
            frame_.enc_hi_bitrate = bitrate;
            frame_.enc_hi_dropped = dropped;
        }
    }
    void updateNetwork(uint16_t fec_k, uint16_t fec_m, uint16_t loss_pct,
                       int16_t rssi, uint16_t rtt_ms) override {
        std::lock_guard<std::mutex> lk(mtx_);
        frame_.net_fec_k = fec_k;
        frame_.net_fec_m = fec_m;
        frame_.net_loss_pct = loss_pct;
        frame_.net_rssi = rssi;
        frame_.net_rtt_ms = rtt_ms;
    }

    void updateFcBridge(bool uart_enabled) override {
        std::lock_guard<std::mutex> lk(mtx_);
        frame_.uart_enabled = uart_enabled ? 1 : 0;
    }

    // 采样系统信息: CPU 占用 / SoC 温度 / 内存占用
    void sampleSystem() override {
        std::lock_guard<std::mutex> lk(mtx_);
        // CPU: 两次采样(间隔50ms)的 busy/total 差
        const CpuSample a = readCpuSample();
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        const CpuSample b = readCpuSample();
        if (b.total > a.total) {
            const uint64_t busy = (b.total - b.idle) - (a.total - a.idle);
            frame_.sys_cpu_pct = (uint8_t)(busy * 100 / (b.total - a.total));
        }
        // SoC 温度: thermal_zone0 输出毫摄氏度
        frame_.sys_temp_c = (uint8_t)(readFirstU64("/sys/class/thermal/thermal_zone0/temp") / 1000);
        // 内存: /proc/meminfo 的 MemTotal / MemAvailable
        uint64_t total = 0, avail = 0;
        {
            std::ifstream in("/proc/meminfo");
            std::string key, unit;
            uint64_t val;
            while (in >> key >> val >> unit) {
                if (key == "MemTotal:") total = val;
                else if (key == "MemAvailable:") avail = val;
            }
        }
        if (total) frame_.sys_mem_pct = (uint8_t)((total - avail) * 100 / total);
    }
    TelemetryFrame snapshot() const override {
        std::lock_guard<std::mutex> lk(mtx_);
        return frame_;
    }

    void setSendCallback(SendCallback cb) override { send_cb_ = std::move(cb); }

private:
    // 周期上报循环: 采样系统 -> 递增序号/时间戳 -> 回调发送
    void loop() {
        const auto period = std::chrono::milliseconds(interval_ms_);
        auto next = std::chrono::steady_clock::now();
        while (running_.load()) {
            sampleSystem();
            {
                std::lock_guard<std::mutex> lk(mtx_);
                ++frame_.seq;
                frame_.ts_us = (uint64_t)std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::steady_clock::now().time_since_epoch()).count();
            }
            if (send_cb_) send_cb_(snapshot());
            next += period;
            std::unique_lock<std::mutex> lk(mtx_);
            cv_.wait_until(lk, next, [this] { return !running_.load(); });
        }
    }

    mutable std::mutex mtx_;
    std::condition_variable cv_;
    std::thread thread_;
    std::atomic<bool> running_{false};
    uint32_t interval_ms_ = 1000;
    TelemetryFrame frame_{};
    SendCallback send_cb_;
};

} // namespace

std::unique_ptr<Telemetry> createTelemetry() { return std::make_unique<TelemetryImpl>(); }
