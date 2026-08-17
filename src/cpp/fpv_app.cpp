// fpv_app.cpp - FPV 主应用实现
// 组装全部模块并串起数据流; 摄像头/编码器/飞控桥接暂用占位实现(硬件阶段替换)。
#include "fpv_app.hpp"
#include "protocol.hpp"
#include "fpv_config.hpp"
#include "camera.hpp"
#include "encoder.hpp"
#include "network.hpp"
#include "fc_bridge.hpp"
#include "telemetry.hpp"
#include "codec.hpp"
#include "router.hpp"
#include <thread>
#include <atomic>
#include <condition_variable>
#include <chrono>
#include <array>
#include <algorithm>
#include <cstring>
#include <iostream>
#include <cstdio>
#include <deque>
#include <mutex>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/stat.h>
#include <unistd.h>

namespace {

// 递归创建文件所在目录(类似 mkdir -p 父目录)
bool mkdirs(const std::string& file_path) {
    const size_t pos = file_path.find_last_of('/');
    if (pos == std::string::npos) return true;
    std::string cur;
    size_t start = 0;
    const std::string dir = file_path.substr(0, pos);
    if (!dir.empty() && dir[0] == '/') { cur = "/"; start = 1; }
    while (start < dir.size()) {
        const size_t sep = dir.find('/', start);
        const std::string part = (sep == std::string::npos)
            ? dir.substr(start) : dir.substr(start, sep - start);
        if (!part.empty()) {
            cur += part;
            ::mkdir(cur.c_str(), 0755);
            cur += "/";
        }
        if (sep == std::string::npos) break;
        start = sep + 1;
    }
    return true;
}

// ==================== 各模块命令适配器(Router 分派目标) ====================
struct CameraSink : CommandSink {
    Camera* cam = nullptr;
    Result onSet(CmdIdSet, const TlvList& recs) override {
        for (const auto& r : recs) {
            switch (r.tag) {
                case cam_tags::EXPOSURE_US:
                    if (r.value.size() >= 4) cam->setExposureUs(rd_u32(r.value.data()));
                    break;
                case cam_tags::GAIN:
                    if (r.value.size() >= 4) cam->setGain(rd_f32(r.value.data()));
                    break;
                case cam_tags::ROI:
                    if (r.value.size() >= 4)
                        cam->setRoi(r.value[0] / 100.0f, r.value[1] / 100.0f,
                                    r.value[2] / 100.0f, r.value[3] / 100.0f);
                    break;
                case cam_tags::FPS:
                    if (r.value.size() >= 4) cam->setSensorFps(rd_u32(r.value.data()));
                    break;
                case cam_tags::STREAM_FPS:
                    if (r.value.size() >= 2) cam->setStreamFps(r.value[0], r.value[1]);
                    break;
                case cam_tags::CAPTURE:
                    if (r.value.size() >= 1 && r.value[0]) {
                        if (r.value[0] == 2) cam->triggerFullresCapture();   // 2=全像素抓拍
                        else cam->triggerCapture();                           // 1=快速抓拍(默认)
                    }
                    break;
                case cam_tags::CONTROL:
                    if (r.value.size() >= 2)
                        cam->setControl(rd_u16(r.value.data()), r.value.data() + 2, r.value.size() - 2);
                    break;
                default: break;
            }
        }
        return Result::OK;
    }
    Result onQuery(CmdIdQuery, const std::vector<uint8_t>& tags, TlvList& out) override {
        auto want = [&](uint8_t t) {
            return tags.empty() || std::find(tags.begin(), tags.end(), t) != tags.end();
        };
        if (want(cam_tags::EXPOSURE_US)) {
            uint8_t b[4]; wr_u32(b, cam->exposureUs());
            out.push_back({cam_tags::EXPOSURE_US, {b, b + 4}});
        }
        if (want(cam_tags::GAIN)) {
            uint8_t b[4]; wr_f32(b, cam->gain());
            out.push_back({cam_tags::GAIN, {b, b + 4}});
        }
        if (want(cam_tags::FPS)) {
            uint8_t b[4]; wr_u32(b, cam->sensorFps());
            out.push_back({cam_tags::FPS, {b, b + 4}});
        }
        if (want(cam_tags::ROI)) {
            float x, y, w, h;
            cam->roi(x, y, w, h);
            uint8_t b[4] = {(uint8_t)(x * 100.0f), (uint8_t)(y * 100.0f),
                            (uint8_t)(w * 100.0f), (uint8_t)(h * 100.0f)};
            out.push_back({cam_tags::ROI, {b, b + 4}});
        }
        if (want(cam_tags::STREAM_FPS)) {
            for (size_t i = 0; i < cam->streamCount(); ++i) {
                if (!cam->streamEnabled(i)) continue;   // 未启用流不返回
                uint8_t b[2] = {(uint8_t)i, cam->streamFps(i)};
                out.push_back({cam_tags::STREAM_FPS, {b, b + 2}});
            }
        }
        return Result::OK;
    }
};
struct EncoderSink : CommandSink {
    Encoder* enc[2] = {nullptr, nullptr};   // [0]=图传 [1]=存储
    Result onSet(CmdIdSet, const TlvList& recs) override {
        for (const auto& r : recs) {
            if (r.tag == enc_tags::BITRATE && r.value.size() >= 4) {
                const uint32_t b = rd_u32(r.value.data());
                if (enc[0]) enc[0]->setBitrate(b);
                if (enc[1]) enc[1]->setBitrate(b);
            } else if (r.tag == enc_tags::GOP && r.value.size() >= 4) {
                const uint32_t g = rd_u32(r.value.data());
                if (enc[0]) enc[0]->setGop(g);
                if (enc[1]) enc[1]->setGop(g);
            } else if (r.tag == enc_tags::CONTROL && r.value.size() >= 12) {
                const uint32_t id = rd_u32(r.value.data());
                const int64_t v = rd_i64(r.value.data() + 4);
                if (enc[0]) enc[0]->setControl(id, v);
                if (enc[1]) enc[1]->setControl(id, v);
            }
        }
        return Result::OK;
    }
    Result onQuery(CmdIdQuery, const std::vector<uint8_t>& tags, TlvList& out) override {
        auto want = [&](uint8_t t) {
            return tags.empty() || std::find(tags.begin(), tags.end(), t) != tags.end();
        };
        if (enc[0] && want(enc_tags::BITRATE)) {
            uint8_t b[4]; wr_u32(b, enc[0]->status().bitrate);
            out.push_back({enc_tags::BITRATE, {b, b + 4}});
        }
        if (enc[0] && want(enc_tags::GOP)) {
            uint8_t b[4]; wr_u32(b, enc[0]->status().gop);
            out.push_back({enc_tags::GOP, {b, b + 4}});
        }
        return Result::OK;
    }
};

struct NetworkSink : CommandSink {
    Network* net = nullptr;
    Result onSet(CmdIdSet, const TlvList& recs) override {
        for (const auto& r : recs) {
            if (r.tag == net_tags::FEC_K && r.value.size() >= 2) net->setFecK(rd_u16(r.value.data()));
            else if (r.tag == net_tags::FEC_M && r.value.size() >= 2) net->setFecM(rd_u16(r.value.data()));
            else if (r.tag == net_tags::FEC_RATIO && r.value.size() >= 2) {
                const uint16_t ratio = rd_u16(r.value.data());
                const uint16_t k = net->linkStatus().fec_k;
                uint16_t m = k + (uint16_t)((uint32_t)k * ratio / 1000);
                if (m < k) m = k;
                net->setFecM(m);
            } else if (r.tag == net_tags::UDP_MTU && r.value.size() >= 2) net->setMtu(rd_u16(r.value.data()));
        }
        return Result::OK;
    }
    Result onQuery(CmdIdQuery, const std::vector<uint8_t>& tags, TlvList& out) override {
        auto want = [&](uint8_t t) {
            return tags.empty() || std::find(tags.begin(), tags.end(), t) != tags.end();
        };
        const Network::LinkStatus ls = net->linkStatus();
        if (want(net_tags::FEC_K)) {
            uint8_t b[2]; wr_u16(b, ls.fec_k);
            out.push_back({net_tags::FEC_K, {b, b + 2}});
        }
        if (want(net_tags::FEC_M)) {
            uint8_t b[2]; wr_u16(b, ls.fec_m);
            out.push_back({net_tags::FEC_M, {b, b + 2}});
        }
        if (want(net_tags::FEC_RATIO)) {
            const uint16_t ratio = ls.fec_k ? (uint16_t)((uint32_t)(ls.fec_m - ls.fec_k) * 1000 / ls.fec_k) : 0;
            uint8_t b[2]; wr_u16(b, ratio);
            out.push_back({net_tags::FEC_RATIO, {b, b + 2}});
        }
        if (want(net_tags::UDP_MTU)) {
            uint8_t b[2]; wr_u16(b, ls.mtu);
            out.push_back({net_tags::UDP_MTU, {b, b + 2}});
        }
        return Result::OK;
    }
};
// ==================== FPV 主应用实现 ====================
class FpvAppImpl : public FpvApp {
public:
    ~FpvAppImpl() override { stop(); }

    Result init(const std::string& config_path) override {
        config_ = createConfig();
        if (!config_->load(config_path)) return Result::ERR_CFG;
        const AppConfig& cfg = config_->cfg();

        codec_ = createCodec();
        router_ = createRouter();
        telemetry_ = createTelemetry();
        network_ = createNetwork();
        camera_ = createCamera();
        enc_[0] = createEncoder();
        if (cfg.streams.size() > 1 && cfg.streams[1].enabled)
            enc_[1] = createEncoder();
        storage_enabled_ = (enc_[1] != nullptr);   // 存储路关闭时不创建视频文件
        fc_ = createFcBridge();

        if (!network_->init(cfg.network.local_port, cfg.network.server_addr,
                            cfg.network.server_port, cfg.network.mtu,
                            cfg.fec.fec_k, cfg.fec.fec_m, cfg.fec.fec_m_max))
            return Result::ERR_IO;

        // 初始化编码器(按流配置)
        const AppConfig::StreamCfg& lo = cfg.streams[0];
        EncoderParams p;
        p.device = cfg.encoder_device;
        p.width = lo.width; p.height = lo.height; p.fps = lo.fps;
        p.bitrate = lo.bitrate; p.gop = lo.gop;
        enc_[0]->init(0, p);
        if (enc_[1]) {
            const AppConfig::StreamCfg& hi = cfg.streams[1];
            EncoderParams q = p;
            q.width = hi.width; q.height = hi.height; q.fps = hi.fps;
            q.bitrate = hi.bitrate; q.gop = hi.gop;
            enc_[1]->init(1, q);
        }
        camera_->init(cfg.camera, cfg.streams);
        camera_->setPhotoDir(cfg.photo_dir);
        storage_file_ = cfg.storage_file;
        // 应用配置的曝光/增益(否则 AE 自动在暗环境长曝光, 会把 sensor 帧率拖低)
        if (cfg.camera.exposure_us) camera_->setExposureUs(cfg.camera.exposure_us);
        if (cfg.camera.gain > 0.0f) camera_->setGain(cfg.camera.gain);
        fc_->init(cfg.uart.device, cfg.uart.baudrate);

        wireDataFlow();
        return Result::OK;
    }

    // 编码器回调只复制码流并入队，避免 FEC/磁盘 IO 阻塞编码器线程。
    void processEncoded(size_t idx, const EncodedFrame& f) {
        if (!f.data || f.size == 0) return;
        OutputJob job;
        job.sequence = f.sequence;
        job.data.assign(f.data, f.data + f.size);
        {
            std::lock_guard<std::mutex> lk(output_mtx_);
            auto& q = idx == 0 ? network_queue_ : storage_queue_;
            if (q.size() >= kOutputQueueLimit) q.pop_front();
            q.push_back(std::move(job));
        }
        output_cv_.notify_all();
    }

    void startOutputWorkers() {
        {
            std::lock_guard<std::mutex> lk(output_mtx_);
            output_running_ = true;
        }
        network_thread_ = std::thread([this] { networkOutputLoop(); });
        storage_thread_ = std::thread([this] { storageOutputLoop(); });
    }

    void stopOutputWorkers() {
        {
            std::lock_guard<std::mutex> lk(output_mtx_);
            output_running_ = false;
        }
        output_cv_.notify_all();
        if (network_thread_.joinable()) network_thread_.join();
        if (storage_thread_.joinable()) storage_thread_.join();
        std::lock_guard<std::mutex> lk(output_mtx_);
        network_queue_.clear();
        storage_queue_.clear();
    }

    void networkOutputLoop() {
        while (true) {
            OutputJob job;
            {
                std::unique_lock<std::mutex> lk(output_mtx_);
                output_cv_.wait(lk, [this] {
                    return !output_running_ || !network_queue_.empty();
                });
                if (network_queue_.empty()) {
                    if (!output_running_) break;
                    continue;
                }
                job = std::move(network_queue_.front());
                network_queue_.pop_front();
            }
            EncodedFrame frame;
            frame.data = job.data.data();
            frame.size = job.data.size();
            frame.sequence = job.sequence;
            network_->sendEncodedFrame(0, frame);
        }
    }

    void storageOutputLoop() {
        if (!storage_enabled_) return;   // 存储路关闭时不创建文件
        mkdirs(storage_file_);
        FILE* file = std::fopen(storage_file_.c_str(), "ab");
        if (!file) {
            std::cerr << "[fpv] cannot open " << storage_file_ << std::endl;
        }
        while (true) {
            OutputJob job;
            {
                std::unique_lock<std::mutex> lk(output_mtx_);
                output_cv_.wait(lk, [this] {
                    return !output_running_ || !storage_queue_.empty();
                });
                if (storage_queue_.empty()) {
                    if (!output_running_) break;
                    continue;
                }
                job = std::move(storage_queue_.front());
                storage_queue_.pop_front();
            }
            if (file) std::fwrite(job.data.data(), 1, job.data.size(), file);
        }
        if (file) {
            std::fflush(file);
            std::fclose(file);
        }
    }

    // 串起各模块数据流
    void wireDataFlow() {
        // 摄像头出帧 -> 对应编码器
        camera_->setFrameCallback([this](size_t idx, const Frame& f) {
            if (idx < 2 && enc_[idx]) enc_[idx]->onFrame(f);
        });
        // 编码器输出 -> 网络(图传) / 存储(hi 当前丢弃, 硬件阶段写 SD)
        enc_[0]->setEncodedCallback([this](size_t idx, const EncodedFrame& f) {
            processEncoded(idx, f);
        });
        if (enc_[1]) enc_[1]->setEncodedCallback([this](size_t idx, const EncodedFrame& f) {
            processEncoded(idx, f);   // 存储路经 processEncoded 统一写文件
        });
        // 网络接收 -> 分派
        network_->setRxCallback([this](const uint8_t* b, size_t n) { onRx(b, n); });
        // 链路联动 -> 编码器
        network_->setLinkHandler([this](uint8_t loss, int16_t rssi) {
            if (enc_[0]) enc_[0]->onLinkChange(loss, rssi);
        });
        // 飞控上行 -> 网络
        fc_->setMavlinkTxCallback([this](const uint8_t* d, size_t n) {
            network_->sendMavlink(d, n);
        });
        // 遥测 -> 网络
        telemetry_->setSendCallback([this](const TelemetryFrame& t) {
            network_->sendTelemetry(t);
        });
        // 路由应答 -> 网络
        router_->setResponseSender([this](CmdTarget tg, uint8_t cid, const TlvList& recs) {
            network_->sendCtrlResponse((uint8_t)tg, cid, recs);
        });
        // 路由 -> 模块命令适配器
        cam_sink_.cam = camera_.get();
        enc_sink_.enc[0] = enc_[0].get();
        enc_sink_.enc[1] = enc_[1] ? enc_[1].get() : nullptr;
        net_sink_.net = network_.get();
        router_->setCamera(&cam_sink_);
        router_->setEncoder(&enc_sink_);
        router_->setNetwork(&net_sink_);
    }
    Result run() override {
        if (running_.exchange(true)) return Result::ERR_BUSY;
        network_->start();
        startOutputWorkers();
        fc_->start();
        camera_->start();
        enc_[0]->start();
        if (enc_[1]) enc_[1]->start();
        refreshTelemetry();   // 先采样一次, 避免首帧遥测字段为 0
        telemetry_->start(config_->cfg().telemetry_interval_ms);

        while (running_.load()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            refreshTelemetry();
        }
        telemetry_->stop();
        camera_->stop();
        enc_[0]->stop();
        if (enc_[1]) enc_[1]->stop();
        stopOutputWorkers();
        fc_->stop();
        network_->stop();
        return Result::OK;
    }

    void stop() override { running_.store(false); }

    // 网络下行数据报分派
    void onRx(const uint8_t* buf, size_t len) {
        MsgType type; uint32_t seq; const uint8_t* pay; size_t plen;
        if (!codec_->decodeDatagram(buf, len, type, seq, pay, plen)) return;
        switch (type) {
            case MsgType::CTRL_SET: {
                CmdTarget tg; CmdIdSet cmd; TlvList recs;
                if (codec_->decodeCtrlSet(pay, plen, tg, cmd, recs)) {
                    router_->dispatchSet(tg, cmd, recs);
                    if (cmd == CmdIdSet::WRITE_PERSIST) {
                        applySetToConfig(tg, recs);
                        config_->persist();
                    } else if (cmd == CmdIdSet::RELOAD) {
                        config_->reload();
                        applyConfigToModules();
                    }
                }
                break;
            }
            case MsgType::CTRL_QUERY: {
                CmdTarget tg; CmdIdQuery cmd; std::vector<uint8_t> tags; TlvList recs;
                if (codec_->decodeCtrlQuery(pay, plen, tg, cmd, tags))
                    router_->dispatchQuery(tg, cmd, tags, recs);
                break;
            }
            case MsgType::REMOTE_CONTROL:
                fc_->sendToFlightCtrl(pay, plen);   // MAVLink 旁路直通
                break;
            case MsgType::LINK_STATS: {
                LinkStats s;
                if (codec_->decodeLinkStats(pay, plen, s)) network_->onLinkStats(s);
                break;
            }
            default: break;
        }
    }

    // 把 CTRL_SET 记录同步回 AppConfig(供 WRITE_PERSIST 写回 config.txt)
    void applySetToConfig(CmdTarget tg, const TlvList& recs) {
        AppConfig& cfg = config_->cfg();
        if (tg == CmdTarget::CAMERA) {
            for (const auto& r : recs) {
                if (r.tag == cam_tags::EXPOSURE_US && r.value.size() >= 4)
                    cfg.camera.exposure_us = rd_u32(r.value.data());
                else if (r.tag == cam_tags::GAIN && r.value.size() >= 4)
                    cfg.camera.gain = rd_f32(r.value.data());
                else if (r.tag == cam_tags::STREAM_FPS && r.value.size() >= 2) {
                    const size_t idx = r.value[0];
                    if (idx < cfg.streams.size()) cfg.streams[idx].fps = r.value[1];
                } else if (r.tag == cam_tags::ROI && r.value.size() >= 4) {
                    char buf[64];
                    std::snprintf(buf, sizeof(buf), "%.2f,%.2f,%.2f,%.2f",
                                  r.value[0] / 100.0f, r.value[1] / 100.0f,
                                  r.value[2] / 100.0f, r.value[3] / 100.0f);
                    cfg.camera.roi = buf;
                }
            }
        } else if (tg == CmdTarget::ENCODER) {
            for (const auto& r : recs) {
                if (r.tag == enc_tags::BITRATE && r.value.size() >= 4) {
                    const uint32_t b = rd_u32(r.value.data());
                    for (auto& s : cfg.streams) s.bitrate = b;
                } else if (r.tag == enc_tags::GOP && r.value.size() >= 4) {
                    const uint32_t g = rd_u32(r.value.data());
                    for (auto& s : cfg.streams) s.gop = g;
                }
            }
        } else if (tg == CmdTarget::NETWORK) {
            for (const auto& r : recs) {
                if (r.tag == net_tags::FEC_K && r.value.size() >= 2)
                    cfg.fec.fec_k = rd_u16(r.value.data());
                else if (r.tag == net_tags::FEC_M && r.value.size() >= 2)
                    cfg.fec.fec_m = rd_u16(r.value.data());
                else if (r.tag == net_tags::UDP_MTU && r.value.size() >= 2)
                    cfg.network.mtu = rd_u16(r.value.data());
            }
        }
    }

    // 把当前配置中的软参数应用到各模块(供 RELOAD 使用)
    void applyConfigToModules() {
        const AppConfig& cfg = config_->cfg();
        if (cfg.camera.exposure_us) camera_->setExposureUs(cfg.camera.exposure_us);
        if (cfg.camera.gain > 0.0f) camera_->setGain(cfg.camera.gain);
        if (!cfg.streams.empty()) {
            if (enc_[0]) { enc_[0]->setBitrate(cfg.streams[0].bitrate); enc_[0]->setGop(cfg.streams[0].gop); }
        }
        if (cfg.streams.size() > 1 && enc_[1]) {
            enc_[1]->setBitrate(cfg.streams[1].bitrate);
            enc_[1]->setGop(cfg.streams[1].gop);
        }
        network_->setFecK(cfg.fec.fec_k);
        network_->setFecM(cfg.fec.fec_m);
        network_->setMtu(cfg.network.mtu);
    }

    // 定期把各模块状态刷新到遥测
    void refreshTelemetry() {
        const Camera::Status cs = camera_->status();
        telemetry_->updateCamera(cs.fps, cs.exposure_us, cs.gain, cs.temp_c);
        if (enc_[0]) {
            const Encoder::Status es = enc_[0]->status();
            telemetry_->updateEncoder(0, es.bitrate, es.curr_bitrate, es.fps, es.dropped, es.enabled);
        }
        if (enc_[1]) {
            const Encoder::Status es = enc_[1]->status();
            telemetry_->updateEncoder(1, es.bitrate, es.curr_bitrate, es.fps, es.dropped, es.enabled);
        }
        const Network::LinkStatus ls = network_->linkStatus();
        telemetry_->updateNetwork(ls.fec_k, ls.fec_m, ls.loss_pct, ls.rssi, ls.rtt_ms);
        telemetry_->updateFcBridge(fc_->status().uart_enabled);
    }
    // 各模块访问(供守护进程/测试注入与外部查询)
    Config*    config() const override { return config_.get(); }
    Camera*    camera() const override { return camera_.get(); }
    Encoder*   encoder(size_t index) const override {
        return index < 2 ? enc_[index].get() : nullptr;
    }
    Network*   network() const override { return network_.get(); }
    FcBridge*  fcBridge() const override { return fc_.get(); }
    Telemetry* telemetry() const override { return telemetry_.get(); }
    Codec*     codec() const override { return codec_.get(); }
    Router*    router() const override { return router_.get(); }

private:
    std::unique_ptr<Config>    config_;
    std::unique_ptr<Codec>     codec_;
    std::unique_ptr<Router>    router_;
    std::unique_ptr<Telemetry> telemetry_;
    std::unique_ptr<Network>   network_;
    std::unique_ptr<Camera>    camera_;
    std::unique_ptr<Encoder>   enc_[2];
    std::unique_ptr<FcBridge>  fc_;
    CameraSink   cam_sink_;
    EncoderSink  enc_sink_;
    NetworkSink  net_sink_;
    std::atomic<bool> running_{false};
    std::string   storage_file_;
    bool          storage_enabled_ = false;

    struct OutputJob {
        uint32_t sequence = 0;
        std::vector<uint8_t> data;
    };
    static constexpr size_t kOutputQueueLimit = 8;
    std::mutex output_mtx_;
    std::condition_variable output_cv_;
    bool output_running_ = false;
    std::deque<OutputJob> network_queue_;
    std::deque<OutputJob> storage_queue_;
    std::thread network_thread_;
    std::thread storage_thread_;
};

} // namespace

std::unique_ptr<FpvApp> createFpvApp() { return std::make_unique<FpvAppImpl>(); }
