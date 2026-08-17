// fc_bridge.hpp - 飞控交互类接口
// MAVLink 双向透传: UDP <-> 串口, 不解码/不缓存/不重组。
// 说明：仅接口声明, 不含实现。
#pragma once
#include "types.hpp"
#include <cstdint>
#include <string>
#include <memory>
#include <functional>

class FcBridge {
public:
    // 打开并配置串口(设备/波特率)
    virtual bool init(const std::string& device, uint32_t baudrate) = 0;
    virtual void start() = 0;
    virtual void stop() = 0;

    // 下行: UDP 收到的 MAVLink -> 原样写串口(即时执行, 低延迟)
    virtual void sendToFlightCtrl(const uint8_t* data, size_t len) = 0;

    // 上行: 串口收到的 MAVLink 原样交给回调(通常由网络类上行发送)
    using MavlinkTxCallback = std::function<void(const uint8_t* data, size_t len)>;
    virtual void setMavlinkTxCallback(MavlinkTxCallback cb) = 0;

    // ---- 状态(供遥测) ----
    struct Status {
        bool uart_enabled = false; // 串口是否打开
    };
    virtual Status status() const = 0;

    virtual ~FcBridge() = default;
};

// 创建飞控交互类实例(串口实现, 无串口时状态上报关闭)
std::unique_ptr<FcBridge> createFcBridge();
