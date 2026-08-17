// daemon.hpp - 守护进程接口
// 负责 FPV 进程的启动、保活、退出, 使用心跳看门狗。
// 说明：仅接口声明, 不含实现。
#pragma once
#include "types.hpp"
#include <string>
#include <memory>

class Daemon {
public:
    // 启动守护: fork + exec FPV 子进程, 启动心跳看门狗线程
    // fpv_bin: FPV 可执行文件路径; config_path: 传给子进程的配置文件
    virtual Result start(const std::string& fpv_bin,
                         const std::string& config_path,
                         uint32_t heartbeat_ms,   // 心跳周期(ms)
                         uint32_t max_restarts) = 0; // 快速重启上限
    // 停止: 优雅终止子进程(宽限期后 SIGKILL), 退出看门狗
    virtual void stop() = 0;

    // 子进程心跳上报入口(子进程周期性调用, 超时判卡死重启)
    virtual void reportHeartbeat() = 0;

    virtual ~Daemon() = default;
};

// 创建守护进程实例
std::unique_ptr<Daemon> createDaemon();
