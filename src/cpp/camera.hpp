// camera.hpp - 摄像头类接口
// 通过 libcamera 控制摄像头, 双流输出(0=图传,1=存储), 支持照片抓拍。
// 说明：仅接口声明, 不含实现。
#pragma once
#include "types.hpp"
#include "fpv_config.hpp"
#include <cstdint>
#include <vector>
#include <memory>

class Camera {
public:
    // 初始化: 按摄像头配置与流配置(分辨率/帧率)配置 libcamera 双流
    virtual bool init(const AppConfig::CameraCfg& cam_cfg,
                      const std::vector<AppConfig::StreamCfg>& streams) = 0;
    virtual void setPhotoDir(const std::string& dir) = 0;   // 抓拍照片保存目录
    virtual void start() = 0;
    virtual void stop() = 0;

    // 出帧回调(每流独立触发): 帧数据生命周期仅限回调内
    virtual void setFrameCallback(FrameCallback cb) = 0;

    // ---- 运行时控制(供 Router / CTRL_SET 调用) ----
    virtual Result setExposureUs(uint32_t us) = 0;    // 0=自动
    virtual Result setGain(float gain) = 0;           // 0=自动
    virtual Result setRoi(float x, float y, float w, float h) = 0; // 相对坐标0..1
    virtual Result setSensorFps(uint32_t fps) = 0;    // 全局帧率 1..120
    virtual Result setStreamFps(size_t index, uint8_t fps) = 0; // 某路抽帧
    virtual Result triggerCapture() = 0;              // 快速抓拍: 从视频流取一帧(零切换, ~20ms)
    virtual Result triggerFullresCapture() = 0;       // 全像素抓拍: 切 4608x2592 抓拍后切回(中断 ~0.8s)
    virtual Result setControl(uint16_t ctrl_id, const uint8_t* value, size_t len) = 0;
    // ---- 查询(供 CTRL_QUERY) ----
    virtual uint32_t exposureUs() const = 0;
    virtual float    gain() const = 0;
    virtual uint32_t sensorFps() const = 0;
    virtual uint8_t  streamFps(size_t index) const = 0;
    virtual size_t   streamCount() const = 0;          // 流总数
    virtual bool     streamEnabled(size_t index) const = 0; // 某流是否启用
    virtual bool     roi(float& x, float& y, float& w, float& h) const = 0;

    // ---- 状态(供遥测) ----
    struct Status {
        uint8_t  fps = 0;           // 实际输出帧率
        uint32_t exposure_us = 0;   // 当前曝光(us)
        float    gain = 0.0f;       // 当前增益
        int16_t  temp_c = 0;        // 传感器温度(0.1℃)
        bool     capturing = false; // 是否正在抓拍(切换配置中)
    };
    virtual Status status() const = 0;

    virtual ~Camera() = default;
};

// 创建摄像头类实例(libcamera 实现, 无摄像头时 simulation 降级)
std::unique_ptr<Camera> createCamera();
