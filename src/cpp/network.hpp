// network.hpp - 网络类接口
// UDP 单端口收发 + ZFEC 前向纠错 + 信号/丢包检测 + 自适应 FEC 决策。
// 说明：仅接口声明, 不含实现。
#pragma once
#include "types.hpp"
#include "protocol.hpp"
#include <cstdint>
#include <string>
#include <functional>
#include <memory>

class Network {
public:
    // 初始化: 本地端口/服务器/MTU/初始 FEC 参数
    virtual bool init(uint16_t local_port, const std::string& server_addr,
                      uint16_t server_port, uint16_t mtu,
                      uint16_t fec_k, uint16_t fec_m, uint16_t fec_m_max) = 0;
    virtual void start() = 0;
    virtual void stop() = 0;

    // ---- 发送 ----
    // 发送一路编码帧(内部做 FEC 切块分包; 当前仅图传路 stream_index=0)
    virtual void sendEncodedFrame(size_t stream_index, const EncodedFrame& frame) = 0;
    // 发送遥测帧(强制周期发送, 兼 NAT 保活/注册)
    virtual void sendTelemetry(const TelemetryFrame& telem) = 0;
    // 发送查询应答(CTRL_RESPONSE, 上行)
    virtual void sendCtrlResponse(uint8_t target, uint8_t cmd_id,
                                  const TlvList& records) = 0;
    // 发送上行 MAVLink(飞控 -> 地面端, 原样透传)
    virtual void sendMavlink(const uint8_t* data, size_t len) = 0;
    // ---- 接收 ----
    // 下行数据报接收回调(已通过 magic/cksum 校验的完整数据报)
    using RxCallback = std::function<void(const uint8_t* datagram, size_t len)>;
    virtual void setRxCallback(RxCallback cb) = 0;

    // ---- 链路质量与自适应 FEC ----
    struct LinkStatus {
        uint16_t fec_k = 10;    // 当前 FEC k
        uint16_t fec_m = 12;    // 当前 FEC m
        uint16_t mtu = 1400;    // 当前 UDP 数据报上限
        uint16_t loss_pct = 0;  // 丢包率(千分比)
        int16_t  rssi = 0;      // 信号强度(dBm, 负值)
        uint16_t rtt_ms = 0;    // RTT 估计(ms)
    };
    virtual LinkStatus linkStatus() const = 0;

    // 编码器联动回调: 链路质量变化时通知编码器调码率/帧率
    using LinkHandler = std::function<void(uint8_t loss_pct, int16_t rssi)>;
    virtual void setLinkHandler(LinkHandler h) = 0;

    // 接收 LINK_STATS(服务器回报)并更新丢包率统计
    virtual void onLinkStats(const LinkStats& stats) = 0;

    // ---- 运行时调整(供 CTRL_SET target=NETWORK 使用) ----
    virtual Result setFecK(uint16_t k) = 0;    // fec_k 数据块数 1..128
    virtual Result setFecM(uint16_t m) = 0;    // fec_m 总块数 k..256
    virtual Result setMtu(uint16_t mtu) = 0;   // udp_mtu 576..9000

    virtual ~Network() = default;
};

// 创建网络类实例
std::unique_ptr<Network> createNetwork();
