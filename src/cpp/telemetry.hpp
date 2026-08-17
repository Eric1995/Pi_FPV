// telemetry.hpp - 遥测类接口
// 聚合摄像头/编码器/网络/飞控桥接/系统状态, 强制周期(默认1Hz)产出遥测帧。
// 说明：仅接口声明, 不含实现。
#pragma once
#include "types.hpp"
#include "protocol.hpp"
#include <cstdint>
#include <functional>
#include <memory>

class Telemetry {
public:
    // 启动/停止周期上报(interval_ms 来自配置 TELEMETRY_INTERVAL_MS)
    virtual bool start(uint32_t interval_ms) = 0;
    virtual void stop() = 0;

    // ---- 各模块上报状态(原子快照, 由各模块主动调用) ----
    virtual void updateCamera(uint8_t fps, uint32_t exposure_us,
                              float gain, int16_t temp_c) = 0;
    virtual void updateEncoder(size_t index, uint32_t bitrate,
                               uint32_t curr_bitrate, uint8_t fps,
                               uint32_t dropped, bool enabled) = 0;
    virtual void updateNetwork(uint16_t fec_k, uint16_t fec_m,
                               uint16_t loss_pct, int16_t rssi,
                               uint16_t rtt_ms) = 0;
    virtual void updateFcBridge(bool uart_enabled) = 0;

    // 采样系统信息(CPU占用/温度/内存, 从 /proc /sys 读取)
    virtual void sampleSystem() = 0;

    // 生成当前遥测帧快照
    virtual TelemetryFrame snapshot() const = 0;

    // 遥测帧产出回调(通常交给网络类发送)
    using SendCallback = std::function<void(const TelemetryFrame& telem)>;
    virtual void setSendCallback(SendCallback cb) = 0;

    virtual ~Telemetry() = default;
};

// 创建遥测类实例
std::unique_ptr<Telemetry> createTelemetry();
