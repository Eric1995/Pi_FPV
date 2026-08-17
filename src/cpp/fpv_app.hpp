// fpv_app.hpp - FPV 主应用接口
// 组装全部模块(配置/摄像头/编码器/网络/飞控桥接/遥测/编解码/路由)并串起数据流。
// 说明：仅接口声明, 不含实现。
#pragma once
#include "types.hpp"
#include <string>
#include <memory>

class Config;
class Camera;
class Encoder;
class Network;
class FcBridge;
class Telemetry;
class Codec;
class Router;

class FpvApp {
public:
    // 加载配置并初始化全部模块; 任一关键模块失败返回错误码
    virtual Result init(const std::string& config_path) = 0;
    // 启动数据管线并阻塞运行, 直到 stop() 被调用
    virtual Result run() = 0;
    virtual void   stop() = 0;

    // 各模块访问(供守护进程/测试注入与外部查询)
    virtual Config*    config() const = 0;
    virtual Camera*    camera() const = 0;
    virtual Encoder*   encoder(size_t index) const = 0;   // 0=图传 1=存储
    virtual Network*   network() const = 0;
    virtual FcBridge*  fcBridge() const = 0;
    virtual Telemetry* telemetry() const = 0;
    virtual Codec*     codec() const = 0;
    virtual Router*    router() const = 0;

    virtual ~FpvApp() = default;
};

// 创建 FPV 主应用实例
std::unique_ptr<FpvApp> createFpvApp();
