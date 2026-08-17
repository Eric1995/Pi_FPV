# pifpv 通信协议文档

> 本文档定义 FPV 天空端与服务器/地面端之间通过**单 UDP 端口**传输的完整通信协议。
> 与设计文档（pifpv_design.md §6）配套，本文档细化到**每个字节**的布局与含义。

---

## 1. 概述

- **传输层**：UDP，整个 FPV 只使用一个本地端口（收发复用），发往服务器后由服务器原路返回。
- **字节序**：所有多字节字段均为**小端（Little-Endian）**。
- **数据报结构**：每条 UDP 数据报 = 外层帧头 + payload + 帧尾校验字节。
- **通用校验**：每条数据报末尾带 1 字节 cksum（CRC-8，多项式 0x07），校验失败整包丢弃。
- **统一帧头**：所有消息共用同一个 8 字节帧头；target/cmd_id 等命令字段在 CTRL_SET/CTRL_QUERY 的 payload 内。
---

## 2. 外层 UDP 数据报

### 2.1 帧结构（通用）

```
偏移  长度  字段      说明
0     1     magic    固定 0xA5，帧同步标识
1     1     type     消息类型，见 §3
2     4     seq      数据报序号(u32 LE)，发送侧每发一包 +1，用于丢包统计与去重
6     2     len      payload 字节数(u16 LE)，不含帧头与帧尾 cksum
8     len   payload  消息体（依 type 而定）
末尾  1     cksum    CRC-8(poly 0x07, init 0x00)，覆盖偏移 0 至 payload 末尾全部字节
```

整个数据报长度 = 8 + len + 1，≤ NETWORK_MTU（默认 1400），即 payload 实际上限 = 1400 - 9 = **1391 字节**。

> 注意：外层帧头 seq 是**数据报序号**（服务器据此统计丢包率）；视频包内层 FEC 头还有一个 seq，是**视频帧序号**（接收端据此组帧），二者含义不同。
### 2.2 帧尾校验 cksum

- 算法：**CRC-8**，多项式 `0x07`（CRC-8-ATM），初值 0x00，不取反。
- 计算范围：从偏移 0（magic）到 payload 的最后一个字节（不含 cksum 本身）。
- 接收端：先验 magic，再验 cksum，两者任一失败即丢弃该数据报。

---

## 3. 消息类型（type）总表

| type | 名称 | 方向 | 用途 | payload 内容 |
|---|---|---|---|---|
| 1 | VIDEO_DATA | 上行 | 图传视频 FEC 数据块 | 24B FEC头 + 块数据 |
| 2 | VIDEO_PARITY | 上行 | 图传视频 FEC 冗余块 | 24B FEC头 + 块数据 |
| 3 | TELEMETRY | 上行 | 遥测/状态上报(兼NAT保活注册) | 定长遥测结构(62B) |
| 4 | REMOTE_CONTROL | 下行/上行 | MAVLink 遥控与飞控遥测透传 | MAVLink 帧原样 |
| 5 | CTRL_SET | 下行 | 控制设置(写内存/持久化/重载) | target+cmd_id+TLV |
| 6 | CTRL_QUERY | 下行 | 查询请求(读内存/读配置) | target+cmd_id+tags |
| 7 | CTRL_RESPONSE | 上行 | 查询应答：把被查配置的当前值传回地面端 | target+cmd_id+TLV |
| 8 | LINK_STATS | 下行 | 服务器回报丢包统计 | 定长 12B |

> 预留 type 9~15 供后续扩展。
---

## 4. 消息类型详解

### 4.1 VIDEO_DATA / VIDEO_PARITY（视频 FEC 分包，上行）

视频帧经 zfec（里德-所罗门）切块：每帧拆成若干 (k, m) 纠错组，每组 m 个 UDP
数据报（k 个数据块 + m-k 个冗余块），**任意 k 个块可重建整组**。

- `type=1 (VIDEO_DATA)`：本块为数据块（FEC 头 block < k）；
- `type=2 (VIDEO_PARITY)`：本块为冗余块（FEC 头 block ≥ k）。

payload 布局（外层 payload = 24 字节 FEC 头 + block_size 字节块数据）：
```
偏移  长度  字段         说明
0     4     magic        固定 0x50495633（ASCII "PIV3"），帧内层同步
4     4     seq          视频帧序号(u32 LE)，从 1 起递增，用于组帧/乱序处理
8     4     frame_size   该帧解码后的完整字节数(u32 LE)
12    2     k            本纠错组数据块数(u16 LE)
14    2     m            本纠错组总块数(数据+冗余, u16 LE)
16    2     group        本帧内组索引，从 0 起(u16 LE)
18    2     groups       本帧总组数(u16 LE)
20    2     block        本组内块索引，0..m-1(u16 LE)，≥k 表示冗余块
22    2     block_size   每块 payload 字节数(u16 LE)，帧内统一，不足位零填充
24    block_size  data   块数据
```

- 全局数据块序号 = group × k + 组内序号；FEC 头中的 block 字段为**组内块索引**(0..m-1，≥k 为冗余块)，接收端用 (group, block) 唯一确定一个块。
- 最后一组若不足 k 块，不足部分按空块(全零)参与 zfec 计算并补齐 padding。
- 收到同一帧 seq、组内够 k 个块即重建该组；全部组齐即可重组完整帧。
### 4.2 TELEMETRY（遥测，上行）

- 周期：默认 1000ms（`TELEMETRY_INTERVAL_MS`），**强制周期发送**（兼 NAT 保活/注册）。
- payload：固定长度 **62 字节**，结构如下（均为小端）：

```
偏移  长度  字段                 说明
0     1     ver                 遥测结构版本，当前=1
1     4     seq                 遥测序号(u32 LE)，每帧+1
5     8     ts_us               采集时间戳，微秒(u64 LE)，单调时钟
13    1     cam_fps             摄像头实际输出帧率(u8)
14    4     cam_exposure_us     曝光时间微秒(u32 LE)，0=自动
18    4     cam_gain            模拟增益(f32 LE)，0=自动
22    2     cam_temp_c          传感器温度℃，0.1℃精度(i16 LE)
24    1     enc_lo_fps          图传路编码帧率(u8)
25    4     enc_lo_bitrate      图传路配置码率 bps(u32 LE)
29    4     enc_lo_curr_bitrate 图传路实际码率 bps(u32 LE，FEC联动调整后)
33    4     enc_lo_dropped      图传路累计丢帧计数(u32 LE)
偏移  长度  字段                 说明
37    1     enc_hi_enabled      存储路开关(u8)，1=开 0=关
38    1     enc_hi_fps          存储路编码帧率(u8)
39    4     enc_hi_bitrate      存储路配置码率 bps(u32 LE)
43    4     enc_hi_dropped      存储路累计丢帧计数(u32 LE)
47    2     net_fec_k           当前 FEC k(u16 LE)
49    2     net_fec_m           当前 FEC m(u16 LE)
51    2     net_loss_pct        链路丢包率，千分比(u16 LE，real = 值/10 %)
53    2     net_rssi            信号强度 dBm(i16 LE，负值)
55    2     net_rtt_ms          往返时延估计 ms(u16 LE)
57    1     sys_cpu_pct         CPU 占用率 %(u8)
58    1     sys_temp_c          SoC 温度 ℃(u8)
59    1     sys_mem_pct         内存占用率 %(u8)
60    1     uart_enabled        飞控串口开关(u8)，1=开 0=关/断开
61    1     reserved            保留(u8)，当前=0
```
### 4.3 REMOTE_CONTROL（MAVLink 透传，双向）

- **用途**：地面端 → 飞控 的遥控指令（油门/云台/控制），以及 飞控 → 地面端 的遥测/心跳（HEARTBEAT 等）。
- **payload**：MAVLink 帧**原样字节**，不解码、不重组、不修改校验和。
- **识别**：payload 首字节 `0xFD`=MAVLink2，`0xFE`=MAVLink1；识别后整包原样透传。
- **路径**：
  - 下行：网络类 → 飞控交互类 → 串口 → ArduPilot（旁路直通，不走通用命令链）；
  - 上行：ArduPilot → 串口 → 飞控交互类 → 网络类 → 本消息上行。
- **可靠性**：MAVLink 自身带 CRC 校验，本协议仅透传；外层 cksum 仍校验整包传输正确性。
### 4.4 CTRL_SET（控制设置，下行）

- **用途**：服务器/地面端下发 FPV 配置与动作命令（曝光/增益/码率/抓拍/持久化等）。
- payload 结构（target / cmd_id 在 payload 内）：

```
偏移  长度  字段      说明
0     1     target   目标模块，见下表
1     1     cmd_id   子命令，见下表
2     n     records  TLV 记录(cmd_id=RELOAD 时可为空)
```

| target | 值 | 模块 |
|---|---|---|
| DAEMON | 0 | 守护进程(预留) |
| CAMERA | 1 | 摄像头类 |
| ENCODER | 2 | 编码器类 |
| NETWORK | 3 | 网络类 |

| cmd_id(SET) | 值 | 含义 |
|---|---|---|
| WRITE | 1 | 写入内存并立即生效（重启后丢失） |
| WRITE_PERSIST | 2 | 写入内存生效，并持久化写回 config.txt |
| RELOAD | 3 | 从配置文件重新加载全部配置 |

- **无状态动作型参数**（如 capture 抓拍、RELOAD 重载）：一次性动作，**没有当前值**，不能被持久化、不能被查询；
  cmd_id=WRITE 执行动作、WRITE_PERSIST 只执行不写配置、CTRL_QUERY 查询到该 tag 时应答中省略该记录；
  这类参数在下方各 tag 表中标注为**无状态动作型**。
**TLV 记录**（payload 由若干记录串接而成）：

```
[tag:u8][vlen:u8][value 字节数 = vlen]
```

- 一条 payload 可含多条记录，解析按 tag 分派；持久化由 cmd_id=WRITE_PERSIST 控制。

### 4.5 CTRL_QUERY（配置查询，下行）

- **用途**：地面端查询当前生效（内存）或持久化（配置文件）的配置。
- payload：

```
偏移  长度  字段      说明
0     1     target   目标模块，见 §4.4
1     1     cmd_id   1=读内存当前配置，2=读配置文件持久化配置
2     n     tags     要查询的参数 tag 列表(每个 1 字节)，空=查询全部
```

- **方向**：本消息是下行请求（地面端发问）；被查询的配置值由 FPV 用 **CTRL_RESPONSE**（type=7，上行）应答传回地面端。
- **无状态动作型参数不可查询**：查询到该类 tag（如 capture）时，应答中省略该记录（没有当前值可返回）。

### 4.6 CTRL_RESPONSE（查询应答，上行）

- **用途**：FPV 对 CTRL_QUERY（type=6）的**应答**。地面端的查询请求走下行（CTRL_QUERY），
  而被查询的配置值必须通过本消息**上行传回地面端**——这是读取结果返回的唯一通道。
- **触发**：收到一条合法的 CTRL_QUERY 后，FPV 按请求中的 target / cmd_id / tags 回送本消息。
- payload：

```
偏移  长度  字段      说明
0     1     target   回显请求中的 target(被查询的模块)
1     1     cmd_id   回显请求中的 cmd_id(1=内存当前配置 2=配置文件持久化配置)
2     n     records  TLV 记录：tag=被查询的参数，value=该参数当前值
```

- 请求查了哪些参数就回哪些；CTRL_QUERY 中 tags 为空（查询全部）时，返回该 target 全部可读参数；
- 某参数当前不可读时，在应答中省略该记录；
- 带流索引的参数（如 stream_fps, tag 0x05）：查询时返回**全部启用流各一条记录**，value=[index:u8][fps:u8]，以 value 首字节(index)区分流。

**CAMERA target 的 tag 定义：**

| tag | 参数 | 值编码 |
|---|---|---|
| 0x01 | exposure_us | u32 LE，微秒，0=自动 |
| 0x02 | gain | f32 LE，0=自动 |
| 0x03 | roi | u8[4]：x,y,w,h，各 0..100，真实值=字节/100 |
| 0x04 | fps | u32 LE，传感器帧率 1..120 |
| 0x05 | stream_fps | u8 流索引 + u8 帧率（单独改某路输出帧率） |
| 0x06 | capture | u8：1=触发抓拍（无状态动作型） |
| 0x07 | control | u16 LE libcamera 控件ID + 值字节（类型依控件而定；若控件为一次性动作则按无状态动作型处理） |

- 曝光/增益/ROI/帧率(tag 0x04)为传感器级全局参数，影响全部流；
- stream index 约定：0=图传路(STREAM1，低分辨率)，1=存储路(STREAM2，高分辨率)；
  各流帧率基于传感器全局帧率**抽帧输出**（如全局 30fps、某路配 15fps 则每 2 帧取 1 帧）。
- capture 触发后走切全分辨率→单帧→立即恢复流程，照片异步保存。
**ENCODER target 的 tag 定义：**

| tag | 参数 | 值编码 |
|---|---|---|
| 0x01 | bitrate | u32 LE，码率 bps |
| 0x02 | gop | u32 LE，GOP 帧数 |
| 0x03 | control | u32 LE v4l2 控件ID + i64 LE 值（若控件为一次性动作则按无状态动作型处理） |

**NETWORK target 的 tag 定义：**

| tag | 参数 | 值编码 |
|---|---|---|
| 0x01 | fec_k | u16 LE，数据块数 1..128 |
| 0x02 | fec_m | u16 LE，总块数 k..256 |
| 0x03 | fec_ratio | u16 LE，冗余比例，真实值=值/1000 |
| 0x04 | udp_mtu | u16 LE，576..9000，数据报上限 |

> fec_m 与 fec_ratio 同时给出时以 fec_m 为准。

### 4.7 LINK_STATS（链路统计回报，下行）

- **发送方**：服务器（周期性，默认每 2s）。
- **用途**：网络类据此计算丢包率并做自适应 FEC 决策。
- payload 固定 12 字节：

```
偏移  长度  字段       说明
0     2     window_ms 统计窗口时长 ms(u16 LE)
2     4     received  窗口内收到的数据报数(u32 LE)
6     4     lost      窗口内缺口(丢失)数(u32 LE)
10    2     rtt_ms    往返时延估计 ms(u16 LE)
```

- **丢包率** = lost / (received + lost)，网络类按滑动窗口维护并分级决策（见设计文档 §7）。
---

## 5. 命令示例（完整字节序列）

### 5.1 设置摄像头 ROI（x=0.20,y=0.20,w=0.50,h=0.50）

完整数据报（含外层帧头 + payload + 帧尾校验）：

```
[0xA5][0x05][seq u32][len u16=8]              外层帧头(type=5 CTRL_SET)
  [0x01][0x01]                                 target=camera, cmd_id=WRITE(1)
  [0x03][0x04][0x14][0x14][0x32][0x32]         TLV: tag=roi, vlen=4, x=20,y=20,w=50,h=50
[cksum u8]                                     帧尾校验
```

- 整个数据报 = 帧头 8 字节 + payload 8 字节 + 校验 1 字节 = 17 字节。
- ROI 真实值 = 字节/100：x=0.20、y=0.20、w=0.50、h=0.50。
### 5.2 触发抓拍

```
[0xA5][0x05][seq u32][len=5]                 外层帧头(type=5 CTRL_SET)
  [0x01][0x01]                                target=camera, cmd_id=WRITE(1)
  [0x06][0x01][0x01]                          TLV: tag=capture, vlen=1, 值=1
[cksum]
```

### 5.3 修改图传路码率并持久化（encoder, bitrate=3000000 bps）

```
[0xA5][0x05][seq u32][len=8]                 外层帧头(type=5 CTRL_SET)
  [0x02][0x02]                                target=encoder, cmd_id=WRITE_PERSIST(2)
  [0x01][0x04][0xC0 0xC6 0x2D 0x00]          TLV: tag=bitrate, vlen=4, u32 LE=3000000
[cksum]
```

### 5.4 查询摄像头内存中的曝光与增益（CTRL_QUERY，下行请求）

```
[0xA5][0x06][seq u32][len=4]                 外层帧头(type=6 CTRL_QUERY)
  [0x01][0x01]                                target=camera, cmd_id=读内存(1)
  [0x01][0x02]                                tags: 0x01=曝光, 0x02=增益
[cksum]
```

### 5.5 查询应答（CTRL_RESPONSE，FPV → 地面端，携带被查配置值）

```
[0xA5][0x07][seq u32][len=14]                外层帧头(type=7 CTRL_RESPONSE)
  [0x01][0x01]                                target=camera, cmd_id=1(对应读内存)
  [0x01][0x04][值 u32]                        TLV: exposure_us 当前值
  [0x02][0x04][值 f32]                        TLV: gain 当前值
[cksum]
```

### 5.6 查询两路流的输出帧率（CTRL_QUERY + CTRL_RESPONSE）

请求（查 stream_fps，读内存）：

```
[0xA5][0x06][seq u32][len=3]        外层帧头(type=6 CTRL_QUERY)
  [0x01][0x01]                       target=camera, cmd_id=读内存(1)
  [0x05]                             tags: 0x05=stream_fps(返回全部流)
[cksum]
```

应答（图传路 30fps、存储路 20fps）：

```
[0xA5][0x07][seq u32][len=10]       外层帧头(type=7 CTRL_RESPONSE)
  [0x01][0x01]                       target=camera, cmd_id=1(对应读内存)
  [0x05][0x02][0x00][0x1E]           TLV: stream_fps, index=0(图传), fps=30
  [0x05][0x02][0x01][0x14]           TLV: stream_fps, index=1(存储), fps=20
[cksum]
```

- 同 tag 出现多条 = 每条对应一个启用的流，以 value 首字节(index)区分；
- 0x1E=30、0x14=20（十进制）；若某流未启用则不返回该条记录。

---

## 6. 错误处理

| 错误 | 处理 |
|---|---|
| 外层 magic/cksum 校验失败 | 丢弃该数据报 |
| 视频块丢失 | 由 zfec 组内冗余恢复；组内块不足 k 则整组丢（该帧可能不完整，丢弃） |
| CTRL_SET/CTRL_QUERY 帧格式非法 | 整帧丢弃，不影响其他流 |
| TELEMETRY 丢失 | 忽略，下一周期继续上报（1Hz 自愈） |
| REMOTE_CONTROL 损坏 | MAVLink 自身 CRC 在飞控/地面端检出 |

---

## 附录 A：tag 速查表

| 域 | tag | 含义 | 编码 |
|---|---|---|---|
| cam | 0x01 | 曝光 | u32 |
| cam | 0x02 | 增益 | f32 |
| cam | 0x03 | ROI | u8×4 |
| cam | 0x04 | 帧率 | u32 |
| cam | 0x05 | 流帧率 | u8+u8 |
| cam | 0x06 | 抓拍 | u8 |
| cam | 0x07 | libcamera控件 | u16+值 |
| enc | 0x01 | 码率 | u32 |
| enc | 0x02 | GOP | u32 |
| enc | 0x03 | v4l2控件 | u32+i64 |
| net | 0x01 | fec_k | u16 |
| net | 0x02 | fec_m | u16 |
| net | 0x03 | fec_ratio | u16 |
| net | 0x04 | udp_mtu | u16 |
## 附录 B：待定项（实现期确定）

1. 外层 seq 的初始化值与回绕策略；
2. LINK_STATS 上报周期与统计窗口联调；
3. 上行 MAVLink 是否复用 type=4（建议复用，payload 首字节即可区分方向场景）；
4. 版本历史：
   - v1：初版，定义 8 字节统一帧头 + 8 种消息类型 + CTRL_SET/CTRL_QUERY 命令体系。
