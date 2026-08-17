// protocol.cpp - 通信协议工具实现
// 实现 crc8 / parseTlv / buildTlv (纯逻辑, 无硬件依赖)
#include "protocol.hpp"

uint8_t crc8(const uint8_t* data, size_t len) {
    uint8_t crc = 0;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b)
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ kCrc8Poly)
                               : (uint8_t)(crc << 1);
    }
    return crc;
}
bool parseTlv(const uint8_t* payload, size_t len, TlvList& out) {
    out.clear();
    size_t pos = 0;
    while (pos + 2 <= len) {
        const uint8_t tag  = payload[pos];
        const uint8_t vlen = payload[pos + 1];
        pos += 2;
        if (pos + vlen > len) return false;   // 记录越界: 格式非法
        TlvItem item;
        item.tag = tag;
        item.value.assign(payload + pos, payload + pos + vlen);
        out.push_back(std::move(item));
        pos += vlen;
    }
    return pos == len;   // 必须恰好消费完整个 payload
}

void buildTlv(const TlvList& list, std::vector<uint8_t>& out) {
    for (const auto& item : list) {
        if (item.value.size() > 255) continue;   // vlen 字段上限 255, 超长丢弃
        out.push_back(item.tag);
        out.push_back((uint8_t)item.value.size());
        out.insert(out.end(), item.value.begin(), item.value.end());
    }
}
