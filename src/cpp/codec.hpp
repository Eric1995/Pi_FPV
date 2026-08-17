// codec.hpp - 编解码类接口
// 纯数据层: 外层数据报编解码、控制帧 TLV、遥测编解码、MAVLink 识别。
// 不涉及视频 FEC 分包(属网络类), 不涉及 MAVLink 内容解析。
// 说明：仅接口声明, 不含实现。
#pragma once
#include "types.hpp"
#include "protocol.hpp"
#include <cstdint>
#include <vector>
#include <memory>

class Codec {
public:
    // ---- 外层数据报 ----
    // 解码数据报: 校验 magic + cksum 并解析帧头; 失败返回 false
    virtual bool decodeDatagram(const uint8_t* buf, size_t len,
                                MsgType& type, uint32_t& seq,
                                const uint8_t*& payload, size_t& payload_len) const = 0;
    // 编码数据报: 组装 帧头 + payload + 帧尾校验
    virtual bool encodeDatagram(MsgType type, uint32_t seq,
                                const uint8_t* payload, size_t payload_len,
                                std::vector<uint8_t>& out) const = 0;

    // ---- 控制帧(CTRL_SET / CTRL_QUERY / CTRL_RESPONSE 载荷) ----
    // 解析 SET/RESPONSE 载荷: [target][cmd_id][TLV...]
    virtual bool decodeCtrlSet(const uint8_t* p, size_t len,
                               CmdTarget& target, CmdIdSet& cmd,
                               TlvList& records) const = 0;
    // 解析 QUERY 载荷: [target][cmd_id][tags...]
    virtual bool decodeCtrlQuery(const uint8_t* p, size_t len,
                                 CmdTarget& target, CmdIdQuery& cmd,
                                 std::vector<uint8_t>& tags) const = 0;
    // 构造 SET/RESPONSE 载荷
    virtual void encodeCtrlSet(CmdTarget target, CmdIdSet cmd,
                               const TlvList& records,
                               std::vector<uint8_t>& out) const = 0;
    virtual void encodeCtrlResponse(CmdTarget target, uint8_t cmd_id,
                                    const TlvList& records,
                                    std::vector<uint8_t>& out) const = 0;
    // ---- 遥测 ----
    virtual bool encodeTelemetry(const TelemetryFrame& t, std::vector<uint8_t>& out) const = 0;
    virtual bool decodeTelemetry(const uint8_t* p, size_t len, TelemetryFrame& t) const = 0;

    // ---- 链路统计 ----
    virtual bool encodeLinkStats(const LinkStats& s, std::vector<uint8_t>& out) const = 0;
    virtual bool decodeLinkStats(const uint8_t* p, size_t len, LinkStats& s) const = 0;

    // ---- MAVLink 识别(不解码) ----
    // 首字节 0xFD=MAVLink2, 0xFE=MAVLink1; 识别后整包原样透传
    virtual bool isMavlink(const uint8_t* data, size_t len) const = 0;

    virtual ~Codec() = default;
};

// 创建编解码类实例(纯逻辑实现, 无硬件依赖)
std::unique_ptr<Codec> createCodec();
