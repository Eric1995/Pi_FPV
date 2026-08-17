// router.cpp - 路由类实现
// 把解码后的 CTRL_SET / CTRL_QUERY 分派到各模块的命令处理器。纯逻辑, 无硬件依赖。
#include "router.hpp"

namespace {

class RouterImpl : public Router {
public:
    void setCamera(CommandSink* s) override   { camera_ = s; }
    void setEncoder(CommandSink* s) override  { encoder_ = s; }
    void setNetwork(CommandSink* s) override  { network_ = s; }

    Result dispatchSet(CmdTarget target, CmdIdSet cmd,
                       const TlvList& records) override {
        CommandSink* sink = sinkFor(target);
        if (!sink) return Result::ERR_PARAM;   // 模块未注册或目标非法
        return sink->onSet(cmd, records);
    }

    Result dispatchQuery(CmdTarget target, CmdIdQuery cmd,
                         const std::vector<uint8_t>& tags,
                         TlvList& records) override {
        CommandSink* sink = sinkFor(target);
        if (!sink) return Result::ERR_PARAM;
        const Result r = sink->onQuery(cmd, tags, records);
        // 查询成功后组装应答上行发送(CTRL_RESPONSE)
        if (r == Result::OK && sender_) sender_(target, (uint8_t)cmd, records);
        return r;
    }

    void setResponseSender(ResponseSender sender) override {
        sender_ = std::move(sender);
    }
private:
    // 按目标模块返回已注册的命令处理器
    CommandSink* sinkFor(CmdTarget target) const {
        switch (target) {
            case CmdTarget::CAMERA:  return camera_;
            case CmdTarget::ENCODER: return encoder_;
            case CmdTarget::NETWORK: return network_;
            default:                 return nullptr;   // DAEMON 等暂不支持
        }
    }

    CommandSink*  camera_  = nullptr;
    CommandSink*  encoder_ = nullptr;
    CommandSink*  network_ = nullptr;
    ResponseSender sender_;
};

} // namespace

std::unique_ptr<Router> createRouter() { return std::make_unique<RouterImpl>(); }
