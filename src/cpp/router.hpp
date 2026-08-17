// router.hpp - 路由类接口
// 解析控制消息并分派到各模块; MAVLink 走旁路直通飞控交互类。
// 说明：仅接口声明, 不含实现。
#pragma once
#include "types.hpp"
#include "protocol.hpp"
#include <cstdint>
#include <functional>
#include <vector>
#include <memory>

// 各模块的命令处理接口(路由分派的目标)
struct CommandSink {
    // 处理 CTRL_SET: 应用 TLV 记录; 无状态动作(如抓拍)在此执行
    virtual Result onSet(CmdIdSet cmd, const TlvList& records) = 0;
    // 处理 CTRL_QUERY: 按 tags 查询并填充 records(用于组应答)
    virtual Result onQuery(CmdIdQuery cmd, const std::vector<uint8_t>& tags,
                           TlvList& records) = 0;
    virtual ~CommandSink() = default;
};

class Router {
public:
    // 注册各模块命令处理器
    virtual void setCamera(CommandSink* sink) = 0;
    virtual void setEncoder(CommandSink* sink) = 0;
    virtual void setNetwork(CommandSink* sink) = 0;

    // 分派 CTRL_SET(下行): 目标模块 onSet
    virtual Result dispatchSet(CmdTarget target, CmdIdSet cmd,
                               const TlvList& records) = 0;
    // 分派 CTRL_QUERY(下行): 目标模块 onQuery 填充 records
    virtual Result dispatchQuery(CmdTarget target, CmdIdQuery cmd,
                                 const std::vector<uint8_t>& tags,
                                 TlvList& records) = 0;

    // 查询应答发送回调(通常由网络类实现, 上行发 CTRL_RESPONSE)
    using ResponseSender = std::function<void(CmdTarget target, uint8_t cmd_id,
                                              const TlvList& records)>;
    virtual void setResponseSender(ResponseSender sender) = 0;

    virtual ~Router() = default;
};

// 创建路由类实例(纯逻辑实现, 无硬件依赖)
std::unique_ptr<Router> createRouter();
