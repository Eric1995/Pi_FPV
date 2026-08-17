// codec.cpp - 编解码类实现
// 纯数据层: 外层数据报/控制帧/遥测/链路统计编解码, MAVLink 识别。无硬件依赖。
#include "codec.hpp"
#include <cstring>

namespace {

class CodecImpl : public Codec {
public:
    bool decodeDatagram(const uint8_t* buf, size_t len,
                        MsgType& type, uint32_t& seq,
                        const uint8_t*& payload, size_t& payload_len) const override {
        if (!buf || len < sizeof(UdpHdr) + 1) return false;
        const UdpHdr* h = reinterpret_cast<const UdpHdr*>(buf);
        if (h->magic != kMagic) return false;
        const uint16_t plen = rd_u16(reinterpret_cast<const uint8_t*>(&h->len));
        if (sizeof(UdpHdr) + plen + 1 != len) return false;   // 长度精确匹配
        if (crc8(buf, len - 1) != buf[len - 1]) return false; // 帧尾校验
        type = static_cast<MsgType>(h->type);
        seq  = rd_u32(reinterpret_cast<const uint8_t*>(&h->seq));
        payload = buf + sizeof(UdpHdr);
        payload_len = plen;
        return true;
    }

    bool encodeDatagram(MsgType type, uint32_t seq,
                        const uint8_t* payload, size_t payload_len,
                        std::vector<uint8_t>& out) const override {
        if (payload_len > kMaxPayload) return false;
        out.resize(sizeof(UdpHdr) + payload_len + 1);
        uint8_t* p = out.data();
        p[0] = kMagic;
        p[1] = static_cast<uint8_t>(type);
        wr_u32(p + 2, seq);
        wr_u16(p + 6, static_cast<uint16_t>(payload_len));
        if (payload_len) std::memcpy(p + 8, payload, payload_len);
        p[8 + payload_len] = crc8(p, 8 + payload_len);   // 帧尾校验
        return true;
    }
    bool decodeCtrlSet(const uint8_t* p, size_t len,
                       CmdTarget& target, CmdIdSet& cmd,
                       TlvList& records) const override {
        if (!p || len < 2) return false;
        target = static_cast<CmdTarget>(p[0]);
        cmd    = static_cast<CmdIdSet>(p[1]);
        return parseTlv(p + 2, len - 2, records);
    }

    bool decodeCtrlQuery(const uint8_t* p, size_t len,
                         CmdTarget& target, CmdIdQuery& cmd,
                         std::vector<uint8_t>& tags) const override {
        if (!p || len < 2) return false;
        target = static_cast<CmdTarget>(p[0]);
        cmd    = static_cast<CmdIdQuery>(p[1]);
        tags.assign(p + 2, p + len);
        return true;
    }

    void encodeCtrlSet(CmdTarget target, CmdIdSet cmd,
                       const TlvList& records,
                       std::vector<uint8_t>& out) const override {
        out.clear();
        out.push_back(static_cast<uint8_t>(target));
        out.push_back(static_cast<uint8_t>(cmd));
        buildTlv(records, out);
    }

    void encodeCtrlResponse(CmdTarget target, uint8_t cmd_id,
                            const TlvList& records,
                            std::vector<uint8_t>& out) const override {
        out.clear();
        out.push_back(static_cast<uint8_t>(target));
        out.push_back(cmd_id);
        buildTlv(records, out);
    }
    bool encodeTelemetry(const TelemetryFrame& t, std::vector<uint8_t>& out) const override {
        out.resize(sizeof(TelemetryFrame));
        std::memcpy(out.data(), &t, sizeof(TelemetryFrame));
        return true;
    }
    bool decodeTelemetry(const uint8_t* p, size_t len, TelemetryFrame& t) const override {
        if (!p || len < sizeof(TelemetryFrame)) return false;
        std::memcpy(&t, p, sizeof(TelemetryFrame));
        return true;
    }

    bool encodeLinkStats(const LinkStats& s, std::vector<uint8_t>& out) const override {
        out.resize(sizeof(LinkStats));
        std::memcpy(out.data(), &s, sizeof(LinkStats));
        return true;
    }
    bool decodeLinkStats(const uint8_t* p, size_t len, LinkStats& s) const override {
        if (!p || len < sizeof(LinkStats)) return false;
        std::memcpy(&s, p, sizeof(LinkStats));
        return true;
    }
    // MAVLink 识别: 仅看首字节, 不解析内容
    bool isMavlink(const uint8_t* data, size_t len) const override {
        if (!data || len < 1) return false;
        return data[0] == 0xFD || data[0] == 0xFE;   // MAVLink2 / MAVLink1
    }
};

} // namespace

std::unique_ptr<Codec> createCodec() { return std::make_unique<CodecImpl>(); }
