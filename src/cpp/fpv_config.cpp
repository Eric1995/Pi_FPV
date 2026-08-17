// fpv_config.cpp - 配置类实现
// config.txt(KEY=VALUE, #注释) 的加载/保存/热更新与持久化。纯逻辑, 无硬件依赖。
#include "fpv_config.hpp"
#include <fstream>
#include <cstdlib>
#include <cctype>

namespace {

// 去除首尾空白字符
std::string trim(const std::string& s) {
    size_t b = 0, e = s.size();
    while (b < e && std::isspace((unsigned char)s[b])) ++b;
    while (e > b && std::isspace((unsigned char)s[e - 1])) --e;
    return s.substr(b, e - b);
}

// 解析一行 KEY=VALUE; 空行与 # 注释返回 false
bool parseLine(const std::string& line, std::string& key, std::string& val) {
    std::string s = trim(line);
    if (s.empty() || s[0] == '#') return false;
    size_t eq = s.find('=');
    if (eq == std::string::npos) return false;
    key = trim(s.substr(0, eq));
    val = trim(s.substr(eq + 1));
    return true;
}
// 应用单个配置键到 AppConfig
void applyKey(AppConfig& cfg, const std::string& key, const std::string& val) {
    auto setStream = [&](size_t idx, const std::string& sub, const std::string& v) {
        AppConfig::StreamCfg& s = cfg.streams[idx];
        if      (sub == "ENABLED") s.enabled = (v == "1");
        else if (sub == "WIDTH")   s.width   = (uint32_t)std::atoll(v.c_str());
        else if (sub == "HEIGHT")  s.height  = (uint32_t)std::atoll(v.c_str());
        else if (sub == "FPS")     s.fps     = (uint8_t)std::atoi(v.c_str());
        else if (sub == "BITRATE") s.bitrate = (uint32_t)std::atoll(v.c_str());
        else if (sub == "GOP")     s.gop     = (uint32_t)std::atoll(v.c_str());
    };

    if (key.rfind("STREAM1_", 0) == 0)      setStream(0, key.substr(8), val);
    else if (key.rfind("STREAM2_", 0) == 0) setStream(1, key.substr(8), val);
    else if (key == "CAMERA_HDR")        cfg.camera.hdr = (val == "1");
    else if (key == "CAMERA_HFLIP")      cfg.camera.hflip = (val == "1");
    else if (key == "CAMERA_VFLIP")      cfg.camera.vflip = (val == "1");
    else if (key == "CAMERA_METERING")   cfg.camera.metering = (uint8_t)std::atoi(val.c_str());
    else if (key == "CAMERA_EXPOSURE_US") cfg.camera.exposure_us = (uint32_t)std::atoll(val.c_str());
    else if (key == "CAMERA_GAIN")        cfg.camera.gain = (float)std::atof(val.c_str());
    else if (key == "CAMERA_ROI")         cfg.camera.roi = val;
    else if (key == "ENCODER_DEVICE")     cfg.encoder_device = val;    else if (key == "NETWORK_SERVER_ADDR") cfg.network.server_addr = val;
    else if (key == "NETWORK_SERVER_PORT") cfg.network.server_port = (uint16_t)std::atoi(val.c_str());
    else if (key == "NETWORK_LOCAL_PORT")  cfg.network.local_port  = (uint16_t)std::atoi(val.c_str());
    else if (key == "NETWORK_MTU")         cfg.network.mtu = (uint16_t)std::atoi(val.c_str());
    else if (key == "FEC_K")               cfg.fec.fec_k = (uint16_t)std::atoi(val.c_str());
    else if (key == "FEC_M")               cfg.fec.fec_m = (uint16_t)std::atoi(val.c_str());
    else if (key == "FEC_M_MAX")           cfg.fec.fec_m_max = (uint16_t)std::atoi(val.c_str());
    else if (key == "UART_DEVICE")         cfg.uart.device = val;
    else if (key == "UART_BAUDRATE")       cfg.uart.baudrate = (uint32_t)std::atoll(val.c_str());
    else if (key == "PHOTO_DIR")           cfg.photo_dir = val;
    else if (key == "STORAGE_FILE")        cfg.storage_file = val;
    else if (key == "TELEMETRY_INTERVAL_MS") cfg.telemetry_interval_ms = (uint32_t)std::atoll(val.c_str());
    else if (key == "DAEMON_HEARTBEAT_MS") cfg.daemon.heartbeat_ms = (uint32_t)std::atoll(val.c_str());
    else if (key == "DAEMON_MAX_RESTARTS") cfg.daemon.max_restarts = (uint32_t)std::atoll(val.c_str());
    // 未知键忽略
}
// 写出配置(按固定顺序, 与 config.txt 示例一致)
void writeConfig(std::ofstream& out, const AppConfig& cfg) {
    out << "# ============================================================" << std::endl;
    out << "# pifpv 天空端配置文件 (自动生成)" << std::endl;
    out << "# 格式: KEY=VALUE, # 开头为注释" << std::endl;
    out << "# ============================================================" << std::endl;
    out << std::endl;
    out << "# ---------------- 摄像头 ----------------" << std::endl;
    out << "CAMERA_HDR=" << (cfg.camera.hdr ? 1 : 0) << std::endl;
    out << "CAMERA_HFLIP=" << (cfg.camera.hflip ? 1 : 0) << std::endl;
    out << "CAMERA_VFLIP=" << (cfg.camera.vflip ? 1 : 0) << std::endl;
    out << "CAMERA_METERING=" << (int)cfg.camera.metering << std::endl;
    out << "CAMERA_EXPOSURE_US=" << cfg.camera.exposure_us << std::endl;
    out << "CAMERA_GAIN=" << cfg.camera.gain << std::endl;
    out << "CAMERA_ROI=" << cfg.camera.roi << std::endl;
    out << std::endl;
    const char* names[2] = {"STREAM1", "STREAM2"};
    for (size_t i = 0; i < cfg.streams.size() && i < 2; ++i) {
        const AppConfig::StreamCfg& s = cfg.streams[i];
        out << "# ---------------- " << names[i] << " ----------------" << std::endl;
        out << names[i] << "_ENABLED=" << (s.enabled ? 1 : 0) << std::endl;
        out << names[i] << "_WIDTH=" << s.width << std::endl;
        out << names[i] << "_HEIGHT=" << s.height << std::endl;
        out << names[i] << "_FPS=" << (int)s.fps << std::endl;
        out << names[i] << "_BITRATE=" << s.bitrate << std::endl;
        out << names[i] << "_GOP=" << s.gop << std::endl;
        out << std::endl;
    }    out << "ENCODER_DEVICE=" << cfg.encoder_device << std::endl;
    out << std::endl;
    out << "NETWORK_SERVER_ADDR=" << cfg.network.server_addr << std::endl;
    out << "NETWORK_SERVER_PORT=" << cfg.network.server_port << std::endl;
    out << "NETWORK_LOCAL_PORT=" << cfg.network.local_port << std::endl;
    out << "NETWORK_MTU=" << cfg.network.mtu << std::endl;
    out << std::endl;
    out << "FEC_K=" << cfg.fec.fec_k << std::endl;
    out << "FEC_M=" << cfg.fec.fec_m << std::endl;
    out << "FEC_M_MAX=" << cfg.fec.fec_m_max << std::endl;
    out << std::endl;
    out << "UART_DEVICE=" << cfg.uart.device << std::endl;
    out << "UART_BAUDRATE=" << cfg.uart.baudrate << std::endl;
    out << std::endl;
    out << "PHOTO_DIR=" << cfg.photo_dir << std::endl;
    out << "STORAGE_FILE=" << cfg.storage_file << std::endl;
    out << "TELEMETRY_INTERVAL_MS=" << cfg.telemetry_interval_ms << std::endl;
    out << std::endl;
    out << "DAEMON_HEARTBEAT_MS=" << cfg.daemon.heartbeat_ms << std::endl;
    out << "DAEMON_MAX_RESTARTS=" << cfg.daemon.max_restarts << std::endl;
}

} // namespace
class ConfigImpl : public Config {
public:
    ConfigImpl() { reset(); }

    bool load(const std::string& path) override {
        std::ifstream in(path);
        if (!in) return false;
        path_ = path;
        reset();   // 先恢复默认, 未出现的键用默认值
        std::string line, key, val;
        while (std::getline(in, line)) {
            if (parseLine(line, key, val)) applyKey(cfg_, key, val);
        }
        cfg_.streams[0].enabled = true;   // 图传路不可关闭
        return true;
    }

    bool save(const std::string& path) const override {
        const std::string tmp = path + ".tmp";
        {
            std::ofstream out(tmp);
            if (!out) return false;
            writeConfig(out, cfg_);
        }
        return std::rename(tmp.c_str(), path.c_str()) == 0;
    }

    AppConfig& cfg() override { return cfg_; }
    const AppConfig& cfg() const override { return cfg_; }

    Result persist() override { return save(path_) ? Result::OK : Result::ERR_IO; }
    Result reload() override { return load(path_) ? Result::OK : Result::ERR_IO; }

private:
    // 恢复默认配置(双流: 图传 640x360, 存储 1280x720)
    void reset() {
        cfg_ = AppConfig();
        AppConfig::StreamCfg lo, hi;
        lo.enabled = true;  lo.width = 640;  lo.height = 360; lo.fps = 30;  lo.bitrate = 1000000; lo.gop = 30;
        hi.enabled = true;  hi.width = 1280; hi.height = 720; hi.fps = 30;  hi.bitrate = 8000000; hi.gop = 30;
        cfg_.streams = { lo, hi };
    }

    std::string path_;
    AppConfig   cfg_;
};

std::unique_ptr<Config> createConfig() { return std::make_unique<ConfigImpl>(); }
