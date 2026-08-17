// network.cpp - 网络类实现
// UDP 单端口收发 + ZFEC 前向纠错分包 + 信号/丢包检测 + 自适应 FEC 决策。
// UDP 为标准 POSIX 接口, 可在宿主机测试; 信号源默认读 /proc/net/wireless。
#include "network.hpp"
#include <thread>
#include <mutex>
#include <atomic>
#include <condition_variable>
#include <cstring>
#include <cerrno>
#include <map>
#include <utility>
#include <algorithm>
#include <fstream>
#include <sstream>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <fcntl.h>

extern "C" {
#define restrict
#include "fec.h"
#undef restrict
}

namespace {

// 默认信号源: 从 /proc/net/wireless 读取信号强度(dBm), 失败返回 0
int16_t readWifiRssi() {
    std::ifstream in("/proc/net/wireless");
    if (!in) return 0;
    std::string line;
    std::getline(in, line);   // 表头
    std::getline(in, line);   // 列名
    while (std::getline(in, line)) {
        std::istringstream iss(line);
        std::string iface;
        if (!(iss >> iface)) continue;
        double link = 0, level = 0;
        if (iss >> link >> level) return (int16_t)level;   // level 为信号(dBm)
    }
    return 0;
}
class NetworkImpl : public Network {
public:
    NetworkImpl() = default;
    ~NetworkImpl() override { stop(); }

    bool init(uint16_t local_port, const std::string& server_addr,
              uint16_t server_port, uint16_t mtu,
              uint16_t fec_k, uint16_t fec_m, uint16_t fec_m_max) override {
        fec_init();   // zfec 初始化(幂等), 必须先于 fec_new
        local_port_ = local_port;
        server_addr_ = server_addr;
        server_port_ = server_port;
        mtu_ = mtu;
        fec_k_.store(fec_k);
        fec_m_.store(fec_m);
        fec_m_max_ = fec_m_max;

        sock_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (sock_ < 0) return false;

        sockaddr_in local{};
        local.sin_family = AF_INET;
        local.sin_addr.s_addr = htonl(INADDR_ANY);
        local.sin_port = htons(local_port_);
        if (bind(sock_, (sockaddr*)&local, sizeof(local)) < 0) {
            ::close(sock_);
            sock_ = -1;
            return false;
        }
        // 非阻塞: 网络慢时丢帧而不是阻塞编码器
        const int fl = fcntl(sock_, F_GETFL, 0);
        fcntl(sock_, F_SETFL, fl | O_NONBLOCK);

        std::memset(&dest_, 0, sizeof(dest_));
        dest_.sin_family = AF_INET;
        dest_.sin_port = htons(server_port_);
        inet_pton(AF_INET, server_addr_.c_str(), &dest_.sin_addr);
        return true;
    }

    void start() override {
        if (running_.exchange(true)) return;
        rx_thread_ = std::thread([this] { rxLoop(); });
    }

    void stop() override {
        if (!running_.exchange(false)) return;
        if (sock_ >= 0) { ::close(sock_); sock_ = -1; }   // 唤醒 recvfrom
        if (rx_thread_.joinable()) rx_thread_.join();
        for (auto& [k, code] : fec_cache_) fec_free(code);
        fec_cache_.clear();
    }
    // 每块 payload 大小: MTU 扣除外层帧头/内层FEC头/帧尾校验
    size_t blockSize() const {
        const size_t mtu = mtu_.load() ? mtu_.load() : kDefaultMtu;
        if (mtu <= sizeof(UdpHdr) + sizeof(FecHeader) + 1) return 64;
        return mtu - sizeof(UdpHdr) - sizeof(FecHeader) - 1;
    }

    // 获取(或创建)k/m 对应的 fec 编码器(缓存避免每帧重建)
    fec_t* getFec(uint16_t k, uint16_t m) {
        auto it = fec_cache_.find(std::make_pair(k, m));
        if (it != fec_cache_.end()) return it->second;
        fec_t* c = fec_new(k, m);
        if (c) fec_cache_[std::make_pair(k, m)] = c;
        return c;
    }

    // 发送一个 FEC 块数据报(VIDEO_DATA / VIDEO_PARITY)
    // FEC 头按协议显式小端序列化; magic 在线路上固定为字面 "PIV3"。
    void sendBlock(MsgType type, uint32_t frame_seq, uint32_t frame_size,
                   uint16_t k, uint16_t m, uint16_t group, uint16_t groups,
                   uint16_t block, const uint8_t* data, size_t block_size) {
        std::vector<uint8_t> buf(sizeof(UdpHdr) + sizeof(FecHeader) + block_size + 1);
        uint8_t* p = buf.data();
        p[0] = kMagic;
        p[1] = (uint8_t)type;
        wr_u32(p + 2, dgram_seq_.fetch_add(1));
        wr_u16(p + 6, (uint16_t)(sizeof(FecHeader) + block_size));
        uint8_t* fp = p + sizeof(UdpHdr);
        fp[0] = 'P'; fp[1] = 'I'; fp[2] = 'V'; fp[3] = '3';   // 字面 "PIV3"
        wr_u32(fp + 4, frame_seq);
        wr_u32(fp + 8, frame_size);
        wr_u16(fp + 12, k);
        wr_u16(fp + 14, m);
        wr_u16(fp + 16, group);
        wr_u16(fp + 18, groups);
        wr_u16(fp + 20, block);
        wr_u16(fp + 22, (uint16_t)block_size);
        std::memcpy(fp + sizeof(FecHeader), data, block_size);
        p[sizeof(UdpHdr) + sizeof(FecHeader) + block_size] =
            crc8(p, sizeof(UdpHdr) + sizeof(FecHeader) + block_size);
        if (sock_ >= 0)
            ::sendto(sock_, buf.data(), buf.size(), 0, (sockaddr*)&dest_, sizeof(dest_));
    }
    // 发送任意消息类型的数据报(带外层帧头与帧尾校验)
    void sendPayload(MsgType type, const uint8_t* payload, size_t len) {
        std::vector<uint8_t> buf(sizeof(UdpHdr) + len + 1);
        uint8_t* p = buf.data();
        p[0] = kMagic;
        p[1] = (uint8_t)type;
        wr_u32(p + 2, dgram_seq_.fetch_add(1));
        wr_u16(p + 6, (uint16_t)len);
        if (len) std::memcpy(p + 8, payload, len);
        p[8 + len] = crc8(p, 8 + len);
        if (sock_ >= 0)
            ::sendto(sock_, buf.data(), buf.size(), 0, (sockaddr*)&dest_, sizeof(dest_));
    }

    void sendTelemetry(const TelemetryFrame& telem) override {
        sendPayload(MsgType::TELEMETRY, (const uint8_t*)&telem, sizeof(telem));
    }

    void sendCtrlResponse(uint8_t target, uint8_t cmd_id, const TlvList& records) override {
        std::vector<uint8_t> payload;
        payload.push_back(target);
        payload.push_back(cmd_id);
        buildTlv(records, payload);
        sendPayload(MsgType::CTRL_RESPONSE, payload.data(), payload.size());
    }

    void sendMavlink(const uint8_t* data, size_t len) override {
        sendPayload(MsgType::REMOTE_CONTROL, data, len);
    }
    // 编码帧 FEC 分包发送: 帧切块 -> (k,m) 纠错组 -> 每块一个数据报
    void sendEncodedFrame(size_t stream_index, const EncodedFrame& frame) override {
        (void)stream_index;   // 当前仅图传路一路走网络
        if (sock_ < 0 || !frame.data || frame.size == 0) return;
        const uint16_t k = fec_k_.load();
        const uint16_t m = fec_m_.load();
        const size_t block_size = blockSize();
        const size_t data_blocks = (frame.size + block_size - 1) / block_size;
        const size_t groups = (data_blocks + k - 1) / k;

        fec_t* code = getFec(k, m);
        if (!code) return;

        // 切块(最后一块不足 block_size 的部分用 0 补齐 padding)
        std::vector<std::vector<uint8_t>> blocks(groups * k, std::vector<uint8_t>(block_size, 0));
        for (size_t i = 0; i < data_blocks; ++i) {
            const size_t off = i * block_size;
            const size_t n = std::min(block_size, frame.size - off);
            std::memcpy(blocks[i].data(), frame.data + off, n);
        }

        std::vector<const uint8_t*> src(k);
        std::vector<unsigned> bnums(m - k);
        for (uint16_t g = 0; g < groups; ++g) {
            const size_t base = g * k;
            for (uint16_t i = 0; i < k; ++i) src[i] = blocks[base + i].data();
            // 编码生成 m-k 个冗余块
            std::vector<std::vector<uint8_t>> parity(m - k, std::vector<uint8_t>(block_size));
            std::vector<uint8_t*> fp(m - k);
            for (uint16_t i = 0; i < m - k; ++i) { bnums[i] = k + i; fp[i] = parity[i].data(); }
            fec_encode(code, src.data(), fp.data(), bnums.data(), m - k, block_size);
            // 发送数据块(最后一组不足 k 块的 padding 块只参与计算, 不发送)
            for (uint16_t i = 0; i < k; ++i) {
                if (base + i >= data_blocks) break;
                sendBlock(MsgType::VIDEO_DATA, frame.sequence, (uint32_t)frame.size,
                          k, m, g, (uint16_t)groups, i, blocks[base + i].data(), block_size);
            }
            // 发送冗余块
            for (uint16_t i = 0; i < m - k; ++i)
                sendBlock(MsgType::VIDEO_PARITY, frame.sequence, (uint32_t)frame.size,
                          k, m, g, (uint16_t)groups, k + i, parity[i].data(), block_size);
        }
    }
    // 接收线程: recvfrom 收包 -> 完整数据报交给回调
    void rxLoop() {
        std::vector<uint8_t> buf(65536);
        while (running_.load()) {
            sockaddr_in from{};
            socklen_t flen = sizeof(from);
            const ssize_t n = recvfrom(sock_, buf.data(), buf.size(), 0,
                                       (sockaddr*)&from, &flen);
            if (n < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
                    continue;
                }
                if (errno == EBADF) break;   // socket 已关闭(stop)
                continue;
            }
            if (n > 0 && rx_cb_) rx_cb_(buf.data(), (size_t)n);
        }
    }

    void setRxCallback(RxCallback cb) override { rx_cb_ = std::move(cb); }

    // 服务器回报链路统计: 更新丢包率并触发自适应 FEC 决策
    void onLinkStats(const LinkStats& stats) override {
        const uint64_t total = (uint64_t)stats.received + stats.lost;
        if (total) loss_pct_ = (uint16_t)((uint64_t)stats.lost * 1000 / total);
        rtt_ms_ = stats.rtt_ms;
        adaptiveFec();
    }
    // 自适应 FEC 决策: 按丢包率分级调整 fec_m, 信号差时冗余升档, 带 2s 冷却
    void adaptiveFec() {
        const auto now = std::chrono::steady_clock::now();
        if (now - last_adjust_ < std::chrono::seconds(2)) return;   // 冷却

        rssi_ = readWifiRssi();   // 采样信号强度

        // 分级(loss_pct 为千分比): <1% / 1-5% / 5-15% / >=15%
        uint16_t target_m = 10;
        if      (loss_pct_ < 10)  target_m = 10;
        else if (loss_pct_ < 50)  target_m = 12;
        else if (loss_pct_ < 150) target_m = 14;
        else                      target_m = fec_m_max_;   // 丢包严重: 冗余封顶
        // 信号差(WiFi < -75dBm 等): 冗余基线升一档
        if (rssi_ < -75) target_m = std::min<uint16_t>(fec_m_max_, (uint16_t)(target_m + 2));

        if (target_m != fec_m_.load()) {
            fec_m_.store(target_m);
            last_adjust_ = now;
            // 联动编码器: 冗余到顶仍丢包时由上层降码率/帧率
            if (link_handler_) link_handler_(loss_pct_, rssi_);
        }
    }

    LinkStatus linkStatus() const override {
        LinkStatus s;
        s.fec_k = fec_k_.load();
        s.fec_m = fec_m_.load();
        s.mtu = mtu_.load();
        s.loss_pct = loss_pct_;
        s.rssi = rssi_;
        s.rtt_ms = rtt_ms_;
        return s;
    }

    void setLinkHandler(LinkHandler h) override { link_handler_ = std::move(h); }

    Result setFecK(uint16_t k) override {
        if (k < 1 || k > 128) return Result::ERR_PARAM;
        fec_k_.store(k);
        return Result::OK;
    }
    Result setFecM(uint16_t m) override {
        if (m < fec_k_.load() || m > 256) return Result::ERR_PARAM;
        fec_m_.store(m);
        return Result::OK;
    }
    Result setMtu(uint16_t mtu) override {
        if (mtu < 576 || mtu > 9000) return Result::ERR_PARAM;
        mtu_.store(mtu);
        return Result::OK;
    }
private:
    int sock_ = -1;
    uint16_t local_port_ = 5001;
    std::string server_addr_;
    uint16_t server_port_ = 5000;
    std::atomic<uint16_t> mtu_{kDefaultMtu};
    std::atomic<uint16_t> fec_k_{10};
    std::atomic<uint16_t> fec_m_{12};
    uint16_t fec_m_max_ = 14;   // 冗余上限(仅初始化/命令改, 低并发)
    sockaddr_in dest_{};

    std::atomic<bool> running_{false};
    std::thread rx_thread_;
    std::atomic<uint32_t> dgram_seq_{1};   // 外层数据报序号
    std::map<std::pair<uint16_t, uint16_t>, fec_t*> fec_cache_;

    std::atomic<uint16_t> loss_pct_{0};    // 丢包率(千分比)
    std::atomic<int16_t>  rssi_{0};        // 信号强度(dBm)
    std::atomic<uint16_t> rtt_ms_{0};      // RTT(ms)
    std::chrono::steady_clock::time_point last_adjust_{};

    RxCallback   rx_cb_;
    LinkHandler  link_handler_;
};

} // namespace

std::unique_ptr<Network> createNetwork() { return std::make_unique<NetworkImpl>(); }
