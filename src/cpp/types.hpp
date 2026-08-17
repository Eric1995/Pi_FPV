// types.hpp - pifpv 天空端公共类型定义
// 依据 docs/pifpv_design.md / docs/pifpv_protocol.md 设计。
// 说明：本文件仅定义接口与数据类型，不含实现。
#pragma once

#include <cstdint>
#include <cstddef>
#include <vector>
#include <functional>

// 通用操作结果码
enum class Result : uint8_t {
    OK = 0,              // 成功
    ERR_PARAM = 1,       // 参数非法
    ERR_NOT_INIT = 2,    // 组件未初始化
    ERR_BUSY = 3,        // 组件忙/正在运行
    ERR_NO_CAMERA = 4,   // 无摄像头可用
    ERR_DEVICE = 5,      // 设备(编码器/串口)打开或操作失败
    ERR_IO = 6,          // 网络/文件 IO 错误
    ERR_CFG = 7,         // 配置错误
    ERR_PROTO = 8,       // 协议/报文格式错误
    ERR_NOMEM = 9,       // 内存不足
};
// 原始视频帧：libcamera 出帧后交给编码器
struct Frame {
    uint32_t width = 0;         // 宽度(像素)
    uint32_t height = 0;        // 高度(像素)
    uint32_t stride = 0;        // 每行字节数(对齐后)
    size_t   size = 0;          // 数据字节数
    uint32_t sequence = 0;      // 帧序号(每路独立递增)
    int64_t  timestamp_us = 0;  // 采集时间戳(微秒, 单调时钟)
    const uint8_t* data = nullptr; // 帧数据指针(生命周期由摄像头类管理)
    int      dmabuf_fd = -1;    // dma-buf fd(零拷贝直传编码器)
    size_t   dmabuf_size = 0;   // dma-buf 大小
};

// 编码后帧：H.264 码流, 编码器输出
struct EncodedFrame {
    size_t   size = 0;          // 编码数据字节数
    uint32_t sequence = 0;      // 帧序号
    int64_t  timestamp_us = 0;  // 编码时间戳(微秒)
    bool     is_keyframe = false; // 是否关键帧(IDR)
    const uint8_t* data = nullptr; // 编码数据指针
};

// 摄像头出帧回调：参数为流索引(0=图传,1=存储)与帧
using FrameCallback = std::function<void(size_t stream_index, const Frame& frame)>;
// 编码器出帧回调：参数为流索引(0=图传,1=存储)与编码帧
using EncodedCallback = std::function<void(size_t stream_index, const EncodedFrame& frame)>;
