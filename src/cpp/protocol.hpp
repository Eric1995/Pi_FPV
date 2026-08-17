// protocol.hpp - pifpv 通信协议定义
// 依据 docs/pifpv_protocol.md 定义全部线协议数据结构与常量。
// 说明：本文件仅定义协议类型与接口，不含实现。
#pragma once
#include "types.hpp"
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <vector>

// ==================== 协议常量 ====================
constexpr uint8_t  kMagic      = 0xA5;      // 外层帧头同步标识
constexpr uint32_t kFecMagic   = 0x50495633U; // 视频 FEC 内层标识(PIV3)
constexpr uint16_t kDefaultMtu = 1400;      // 默认 UDP 数据报上限(字节)
constexpr size_t   kMaxPayload = 1391;      // payload 上限 = MTU-帧头8-校验1
constexpr size_t   kMaxTlv     = 1024;      // 控制帧 records 上限
constexpr uint8_t  kCrc8Poly   = 0x07;      // CRC-8 多项式(CRC-8-ATM)
constexpr uint8_t  kTelemVer   = 1;         // 遥测结构版本

// ==================== 消息类型(外层 type) ====================
enum class MsgType : uint8_t {
    VIDEO_DATA     = 1,  // 视频 FEC 数据块(上行)
    VIDEO_PARITY   = 2,  // 视频 FEC 冗余块(上行)
    TELEMETRY      = 3,  // 遥测(上行, 兼 NAT 保活/注册)
    REMOTE_CONTROL = 4,  // MAVLink 透传(双向)
    CTRL_SET       = 5,  // 控制设置(下行)
    CTRL_QUERY     = 6,  // 配置查询(下行)
    CTRL_RESPONSE  = 7,  // 查询应答(上行)
    LINK_STATS     = 8,  // 链路统计回报(下行)
};
// ==================== 外层 UDP 帧头(8 字节) ====================
#pragma pack(push, 1)
struct UdpHdr {
    uint8_t  magic;  // 固定 kMagic(0xA5), 帧同步
    uint8_t  type;   // MsgType 消息类型
    uint32_t seq;    // 数据报序号(小端), 每包+1, 丢包统计/去重
    uint16_t len;    // payload 长度(小端), 不含帧头与帧尾校验
};
#pragma pack(pop)
static_assert(sizeof(UdpHdr) == 8, "UdpHdr must be 8 bytes");

// ==================== 视频 FEC 头(24 字节) ====================
#pragma pack(push, 1)
struct FecHeader {
    uint32_t magic;      // 固定 kFecMagic(PIV3)
    uint32_t seq;        // 视频帧序号(小端), 组帧/乱序处理
    uint32_t frame_size; // 该帧解码后完整字节数(小端)
    uint16_t k;          // 本纠错组数据块数
    uint16_t m;          // 本纠错组总块数(数据+冗余)
    uint16_t group;      // 本帧内组索引(0 起)
    uint16_t groups;     // 本帧总组数
    uint16_t block;      // 组内块索引(0..m-1, >=k 为冗余块)
    uint16_t block_size; // 每块 payload 字节数(帧内统一)
};
#pragma pack(pop)
static_assert(sizeof(FecHeader) == 24, "FecHeader must be 24 bytes");
// ==================== 命令目标与命令 ID ====================
enum class CmdTarget : uint8_t {
    DAEMON  = 0,  // 守护进程(预留)
    CAMERA  = 1,  // 摄像头类
    ENCODER = 2,  // 编码器类
    NETWORK = 3,  // 网络类
};
// CTRL_SET 子命令
enum class CmdIdSet : uint8_t {
    WRITE         = 1, // 写内存并立即生效(重启后丢失)
    WRITE_PERSIST = 2, // 写内存并持久化写回 config.txt
    RELOAD        = 3, // 从配置文件重新加载全部配置
};
// CTRL_QUERY 子命令
enum class CmdIdQuery : uint8_t {
    READ_MEM = 1, // 读内存中当前生效的配置
    READ_CFG = 2, // 读配置文件中持久化的配置
};

// ==================== 各 target 的 TLV 参数 tag ====================
namespace cam_tags {
enum : uint8_t {
    EXPOSURE_US = 0x01, // u32 LE 曝光(us), 0=自动
    GAIN        = 0x02, // f32 LE 增益, 0=自动
    ROI         = 0x03, // u8[4] x,y,w,h 各 0..100(真实值=字节/100)
    FPS         = 0x04, // u32 LE 传感器帧率(全局)
    STREAM_FPS  = 0x05, // u8 流索引 + u8 帧率(该路抽帧输出)
    CAPTURE     = 0x06, // u8 1=触发抓拍(无状态动作型)
    CONTROL     = 0x07, // u16 控件ID + 值(类型依 libcamera 控件)
};
}
namespace enc_tags {
enum : uint8_t {
    BITRATE = 0x01, // u32 LE 码率(bps)
    GOP     = 0x02, // u32 LE GOP 帧数
    CONTROL = 0x03, // u32 控件ID + i64 值(v4l2)
};
}
namespace net_tags {
enum : uint8_t {
    FEC_K     = 0x01, // u16 LE 数据块数(1..128)
    FEC_M     = 0x02, // u16 LE 总块数(k..256)
    FEC_RATIO = 0x03, // u16 LE 冗余比例(真实值=值/1000)
    UDP_MTU   = 0x04, // u16 LE 数据报上限(576..9000)
};
}
// ==================== 遥测帧(固定 62 字节, 上行) ====================
#pragma pack(push, 1)
struct TelemetryFrame {
    uint8_t  ver;                  // 结构版本(当前=1)
    uint32_t seq;                  // 遥测序号(每帧+1)
    uint64_t ts_us;                // 采集时间戳(微秒)
    uint8_t  cam_fps;              // 摄像头实际输出帧率
    uint32_t cam_exposure_us;      // 曝光(us), 0=自动
    float    cam_gain;             // 增益, 0=自动
    int16_t  cam_temp_c;           // 传感器温度(0.1℃)
    uint8_t  enc_lo_fps;           // 图传路编码帧率
    uint32_t enc_lo_bitrate;       // 图传路配置码率(bps)
    uint32_t enc_lo_curr_bitrate;  // 图传路实际码率(联动后)
    uint32_t enc_lo_dropped;       // 图传路累计丢帧计数
    uint8_t  enc_hi_enabled;       // 存储路开关(1=开 0=关)
    uint8_t  enc_hi_fps;           // 存储路编码帧率
    uint32_t enc_hi_bitrate;       // 存储路配置码率(bps)
    uint32_t enc_hi_dropped;       // 存储路累计丢帧计数
    uint16_t net_fec_k;            // 当前 FEC k
    uint16_t net_fec_m;            // 当前 FEC m
    uint16_t net_loss_pct;         // 丢包率(千分比, 值/10 %)
    int16_t  net_rssi;             // 信号强度(dBm, 负值)
    uint16_t net_rtt_ms;           // 往返时延估计(ms)
    uint8_t  sys_cpu_pct;          // CPU 占用率(%)
    uint8_t  sys_temp_c;           // SoC 温度(℃)
    uint8_t  sys_mem_pct;          // 内存占用率(%)
    uint8_t  uart_enabled;         // 飞控串口开关(1=开 0=关/断开)
    uint8_t  reserved;             // 保留(当前=0)
};
#pragma pack(pop)
static_assert(sizeof(TelemetryFrame) == 62, "TelemetryFrame must be 62 bytes");
// ==================== 链路统计回报(固定 12 字节, 服务器下行) ====================
#pragma pack(push, 1)
struct LinkStats {
    uint16_t window_ms;  // 统计窗口时长(ms)
    uint32_t received;   // 窗口内收到数据报数
    uint32_t lost;       // 窗口内缺口(丢失)数
    uint16_t rtt_ms;     // 往返时延估计(ms)
};
#pragma pack(pop)
static_assert(sizeof(LinkStats) == 12, "LinkStats must be 12 bytes");

// ==================== TLV 记录(CTRL_SET / CTRL_RESPONSE 载荷) ====================
struct TlvItem {
    uint8_t tag;                // 参数 tag
    std::vector<uint8_t> value; // 参数值字节
};
using TlvList = std::vector<TlvItem>;  // 一条命令可含多条记录
// ==================== 校验与字节序工具 ====================
// 计算 CRC-8(多项式 0x07, 初值 0x00), 覆盖 [data, data+len)
// 用于外层帧尾校验, 范围 = magic..payload 末尾(不含校验字节本身)
uint8_t crc8(const uint8_t* data, size_t len);

// 小端读取(调用方保证长度足够)
inline uint16_t rd_u16(const uint8_t* p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
inline uint32_t rd_u32(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
inline uint64_t rd_u64(const uint8_t* p) {
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i) v |= (uint64_t)p[i] << (8 * i);
    return v;
}
inline int16_t rd_i16(const uint8_t* p) { return (int16_t)rd_u16(p); }
inline int64_t rd_i64(const uint8_t* p) {
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i) v |= (uint64_t)p[i] << (8 * i);
    return (int64_t)v;
}
inline float   rd_f32(const uint8_t* p) {
    uint32_t u = rd_u32(p);
    float f;
    std::memcpy(&f, &u, sizeof(f));
    return f;
}
// 小端写入(调用方保证缓冲区足够)
inline void wr_u16(uint8_t* p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
inline void wr_u32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
inline void wr_f32(uint8_t* p, float f) { uint32_t u; std::memcpy(&u, &f, sizeof(u)); wr_u32(p, u); }

// 解析 payload 中的 TLV 记录串 -> TlvList; 返回 false 表示格式非法
bool parseTlv(const uint8_t* payload, size_t len, TlvList& out);
// 编码 TlvList -> 字节串(追加到 out)
void buildTlv(const TlvList& list, std::vector<uint8_t>& out);
