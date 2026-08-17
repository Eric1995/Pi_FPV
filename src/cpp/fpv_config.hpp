// fpv_config.hpp - 配置类接口
// 负责 config.txt(KEY=VALUE 格式)的加载/保存/热更新与持久化。
// 对应 docs/pifpv_design.md 附录 A。仅接口声明, 不含实现。
#pragma once
#include "types.hpp"
#include <string>
#include <vector>
#include <memory>

// 全局配置(与 config.txt 键一一对应)
struct AppConfig {
    // ---- 摄像头 ----
    struct CameraCfg {
        bool        hdr = true;      // CAMERA_HDR  0=off 1=auto
        bool        hflip = false;   // CAMERA_HFLIP 水平翻转
        bool        vflip = false;   // CAMERA_VFLIP 垂直翻转
        uint8_t     metering = 1;    // CAMERA_METERING 1=中央 2=点 3=矩阵
        uint32_t    exposure_us = 0; // CAMERA_EXPOSURE_US 曝光(us), 0=自动
        float       gain = 0.0f;     // CAMERA_GAIN 增益, 0=自动
        std::string roi;             // CAMERA_ROI x,y,w,h(0..1), 空=全帧
    } camera;

    // ---- 双视频链路(0=图传路, 1=存储路) ----
    struct StreamCfg {
        bool     enabled = true;    // 图传路不可关闭(代码强制忽略=0)
        uint32_t width = 640;       // 宽度
        uint32_t height = 360;      // 高度
        uint8_t  fps = 30;          // 帧率
        uint32_t bitrate = 1000000; // 码率(bps)
        uint32_t gop = 30;          // GOP 帧数
    };
    std::vector<StreamCfg> streams;   // [0]=图传路, [1]=存储路

    std::string encoder_device = "/dev/video11"; // ENCODER_DEVICE
    // ---- 网络 ----
    struct NetworkCfg {
        std::string server_addr = "";     // NETWORK_SERVER_ADDR 服务器IP或域名
        uint16_t    server_port = 5000;   // NETWORK_SERVER_PORT 服务器端口
        uint16_t    local_port  = 5001;   // NETWORK_LOCAL_PORT 本地UDP端口(收发复用)
        uint16_t    mtu         = 1400;   // NETWORK_MTU 数据报上限(含帧头)
    } network;

    // ---- ZFEC 前向纠错(初值, 运行时会自适应调整) ----
    struct FecCfg {
        uint16_t fec_k = 10;      // FEC_K 数据块数
        uint16_t fec_m = 12;      // FEC_M 总块数(数据+冗余)
        uint16_t fec_m_max = 14;  // FEC_M_MAX 自适应冗余上限
    } fec;

    // ---- 飞控串口 ----
    struct UartCfg {
        std::string device   = "/dev/ttyAMA0"; // UART_DEVICE
        uint32_t    baudrate = 115200;         // UART_BAUDRATE
    } uart;

    std::string photo_dir = "/data/photos"; // PHOTO_DIR 抓拍保存目录
    std::string storage_file = "/data/storage.h264"; // STORAGE_FILE 存储路视频文件
    uint32_t    telemetry_interval_ms = 1000;          // TELEMETRY_INTERVAL_MS

    // ---- 守护进程 ----
    struct DaemonCfg {
        uint32_t heartbeat_ms = 1000; // DAEMON_HEARTBEAT_MS 心跳周期
        uint32_t max_restarts = 5;    // DAEMON_MAX_RESTARTS 快速重启上限
    } daemon;
};
// 配置类：加载/保存/热更新 config.txt
class Config {
public:
    // 从文件加载配置; 文件不存在或解析失败时使用默认值并返回 false
    virtual bool load(const std::string& path) = 0;
    // 将当前配置原子写回文件(临时文件+rename, 防掉电损坏)
    virtual bool save(const std::string& path) const = 0;

    // 获取配置(可修改/只读)
    virtual AppConfig&       cfg() = 0;             // 可修改(运行时热更新)
    virtual const AppConfig& cfg() const = 0;

    // 持久化当前运行时参数到 config.txt(对应 WRITE_PERSIST)
    virtual Result persist() = 0;
    // 从配置文件重新加载(对应 RELOAD 命令)
    virtual Result reload() = 0;

    virtual ~Config() = default;
};

// 创建配置类实例(纯逻辑实现, 无硬件依赖)
std::unique_ptr<Config> createConfig();
