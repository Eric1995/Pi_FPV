// encoder.hpp - 编码器类接口
// 通过 v4l2_m2m 编码帧数据: 图传路->网络类, 存储路->本地SD卡。
// 说明：仅接口声明, 不含实现。
#pragma once
#include "types.hpp"
#include <cstdint>
#include <string>
#include <memory>

// 单路编码器参数
struct EncoderParams {
    std::string device = "/dev/video11"; // v4l2_m2m 设备
    uint32_t    width = 640;             // 输入分辨率宽
    uint32_t    height = 360;            // 输入分辨率高
    uint8_t     fps = 30;                // 编码帧率
    uint32_t    bitrate = 1000000;       // 码率(bps)
    uint32_t    gop = 30;                // GOP 帧数
};

class Encoder {
public:
    // 初始化一路编码器; 存储路关闭时该路不创建
    virtual bool init(size_t index, const EncoderParams& params) = 0;
    virtual void start() = 0;
    virtual void stop() = 0;

    // 输入一帧(来自摄像头帧队列)
    virtual void onFrame(const Frame& frame) = 0;
    // 编码输出回调(交给网络类或SD存储)
    virtual void setEncodedCallback(EncodedCallback cb) = 0;

    // ---- 运行时控制 ----
    virtual Result setBitrate(uint32_t bitrate) = 0;   // v4l2 码率
    virtual Result setGop(uint32_t gop) = 0;           // v4l2 GOP
    virtual Result setControl(uint32_t ctrl_id, int64_t value) = 0; // v4l2 控件

    // 链路联动(网络类调用): 按丢包率/信号强度调整码率帧率
    virtual void onLinkChange(uint8_t loss_pct, int16_t rssi) = 0;

    // ---- 状态(供遥测) ----
    struct Status {
        bool     enabled = false; // 是否启用
        uint8_t  fps = 0;         // 编码帧率
        uint32_t bitrate = 0;     // 配置码率
        uint32_t curr_bitrate = 0;// 实际码率(联动后)
        uint32_t gop = 0;         // GOP 帧数
        uint32_t dropped = 0;     // 累计丢帧
    };
    virtual Status status() const = 0;

    virtual ~Encoder() = default;
};

// 创建编码器类实例(v4l2_m2m 实现, 无设备时 simulation 降级)
std::unique_ptr<Encoder> createEncoder();
