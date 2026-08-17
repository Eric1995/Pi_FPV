#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
fpv_ctrl.py - pifpv 天空端远程控制指令工具

用于向运行中的 FPV 进程发送控制/查询指令(CTRL_SET / CTRL_QUERY)，
并接收、解析、打印 FPV 上行应答(CTRL_RESPONSE)。

协议依据: docs/pifpv_protocol.md
  - 外层数据报: [magic 0xA5][type][seq u32 LE][len u16 LE][payload][crc8]
  - CRC-8 多项式 0x07, 初值 0x00, 不取反
  - 控制载荷: [target][cmd_id][TLV...], TLV = [tag u8][vlen u8][value]

用法示例:
  # 查询摄像头内存配置(全部参数)
  python3 fpv_ctrl.py --host 192.168.31.94 query --target camera
  # 查询网络配置(读配置文件)
  python3 fpv_ctrl.py query --target network --cfg
  # 设置曝光 20000us 并持久化
  python3 fpv_ctrl.py set --target camera exposure 20000 --persist
  # 设置码率 3Mbps
  python3 fpv_ctrl.py set --target encoder bitrate 3000000
  # 设置 FEC k=10 m=14
  python3 fpv_ctrl.py set --target network fec 10 14
  # 触发抓拍(1=快速 2=全像素)
  python3 fpv_ctrl.py capture 1
  # 重载配置文件
  python3 fpv_ctrl.py reload

说明:
  FPV 通过 config 的 NETWORK_SERVER_ADDR:NETWORK_SERVER_PORT 发送上行应答,
  因此本工具需监听该端口(默认 5000); 控制命令发送到 FPV 的 NETWORK_LOCAL_PORT(默认 5001)。
"""

import argparse
import socket
import struct
import sys
import time

MAGIC = 0xA5

# 外层消息类型
TYPE_CTRL_SET = 5
TYPE_CTRL_QUERY = 6
TYPE_CTRL_RESPONSE = 7

# CmdTarget
TARGETS = {"daemon": 0, "camera": 1, "encoder": 2, "network": 3}

# CmdIdSet / CmdIdQuery
WRITE = 1
WRITE_PERSIST = 2
RELOAD = 3
READ_MEM = 1
READ_CFG = 2

# CAMERA tags
CAM_EXPOSURE_US = 0x01
CAM_GAIN = 0x02
CAM_ROI = 0x03
CAM_FPS = 0x04
CAM_STREAM_FPS = 0x05
CAM_CAPTURE = 0x06
CAM_CONTROL = 0x07
# ENCODER tags
ENC_BITRATE = 0x01
ENC_GOP = 0x02
ENC_CONTROL = 0x03
# NETWORK tags
NET_FEC_K = 0x01
NET_FEC_M = 0x02
NET_FEC_RATIO = 0x03
NET_UDP_MTU = 0x04

_seq = [1]


def crc8(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def build_datagram(typ, payload):
    p = bytes(payload)
    hdr = bytes([MAGIC, typ]) + struct.pack("<I", _seq[0]) + struct.pack("<H", len(p))
    _seq[0] += 1
    return hdr + p + bytes([crc8(hdr + p)])


def tlv(tag, value):
    return bytes([tag, len(value)]) + value


def u16(v):
    return struct.pack("<H", v)


def u32(v):
    return struct.pack("<I", v)


def f32(v):
    return struct.pack("<f", v)


def parse_tlv(data):
    """解析 TLV 记录串, 返回 [(tag, value_bytes), ...]"""
    out = []
    pos = 0
    while pos + 2 <= len(data):
        tag = data[pos]
        vlen = data[pos + 1]
        pos += 2
        if pos + vlen > len(data):
            raise ValueError("TLV 记录越界")
        out.append((tag, data[pos:pos + vlen]))
        pos += vlen
    if pos != len(data):
        raise ValueError("TLV 记录未对齐")
    return out


TAG_NAMES = {
    (1, CAM_EXPOSURE_US): "exposure_us",
    (1, CAM_GAIN): "gain",
    (1, CAM_ROI): "roi",
    (1, CAM_FPS): "fps",
    (1, CAM_STREAM_FPS): "stream_fps",
    (1, CAM_CAPTURE): "capture",
    (1, CAM_CONTROL): "control",
    (2, ENC_BITRATE): "bitrate",
    (2, ENC_GOP): "gop",
    (2, ENC_CONTROL): "control",
    (3, NET_FEC_K): "fec_k",
    (3, NET_FEC_M): "fec_m",
    (3, NET_FEC_RATIO): "fec_ratio",
    (3, NET_UDP_MTU): "udp_mtu",
}


def format_value(target, tag, value):
    if (target, tag) == (1, CAM_EXPOSURE_US) and len(value) >= 4:
        return "%d us" % struct.unpack("<I", value[:4])[0]
    if (target, tag) == (1, CAM_GAIN) and len(value) >= 4:
        return "%.3f" % struct.unpack("<f", value[:4])[0]
    if (target, tag) == (1, CAM_FPS) and len(value) >= 4:
        return "%d fps" % struct.unpack("<I", value[:4])[0]
    if (target, tag) == (1, CAM_ROI) and len(value) >= 4:
        return "x=%.2f y=%.2f w=%.2f h=%.2f" % (value[0] / 100.0, value[1] / 100.0,
                                                value[2] / 100.0, value[3] / 100.0)
    if (target, tag) == (1, CAM_STREAM_FPS) and len(value) >= 2:
        return "stream %d = %d fps" % (value[0], value[1])
    if (target, tag) == (2, ENC_BITRATE) and len(value) >= 4:
        return "%d bps" % struct.unpack("<I", value[:4])[0]
    if (target, tag) == (2, ENC_GOP) and len(value) >= 4:
        return "%d frames" % struct.unpack("<I", value[:4])[0]
    if (target, tag) in ((3, NET_FEC_K), (3, NET_FEC_M), (3, NET_FEC_RATIO), (3, NET_UDP_MTU)) and len(value) >= 2:
        return "%d" % struct.unpack("<H", value[:2])[0]
    return value.hex()


def send_and_recv(host, send_port, listen_port, datagrams, timeout=2.0, label=""):
    """发送数据报并监听 listen_port 上的 CTRL_RESPONSE"""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", listen_port))
    sock.settimeout(0.2)
    for d in datagrams:
        sock.sendto(d, (host, send_port))
        if label:
            print("[TX] %s" % label)
    deadline = time.time() + timeout
    while time.time() < deadline:
        try:
            buf, _ = sock.recvfrom(65536)
        except socket.timeout:
            continue
        if len(buf) < 9 or buf[0] != MAGIC:
            continue
        if crc8(buf[:-1]) != buf[-1]:
            print("[RX] 校验失败, 丢弃", file=sys.stderr)
            continue
        typ = buf[1]
        plen = struct.unpack("<H", buf[6:8])[0]
        payload = buf[8:8 + plen]
        if typ == TYPE_CTRL_RESPONSE:
            return payload
    return None


def print_response(payload):
    if not payload:
        print("(无应答)")
        return
    target = payload[0]
    cmd = payload[1]
    tname = {0: "daemon", 1: "camera", 2: "encoder", 3: "network"}.get(target, str(target))
    cname = "READ_MEM" if cmd == READ_MEM else "READ_CFG"
    print("[RX] CTRL_RESPONSE target=%s cmd=%s" % (tname, cname))
    try:
        for tag, value in parse_tlv(payload[2:]):
            name = TAG_NAMES.get((target, tag), "tag=0x%02x" % tag)
            print("  %-16s = %s" % (name, format_value(target, tag, value)))
    except ValueError as e:
        print("  (解析失败: %s)" % e)


def cmd_query(args):
    target = TARGETS[args.target]
    cmd = READ_CFG if args.cfg else READ_MEM
    payload = bytes([target, cmd])
    if args.tags:
        payload += bytes(args.tags)
    d = build_datagram(TYPE_CTRL_QUERY, payload)
    resp = send_and_recv(args.host, args.port, args.listen_port, [d],
                         timeout=args.timeout, label="CTRL_QUERY %s" % args.target)
    print_response(resp)


def cmd_set(args):
    target = TARGETS[args.target]
    recs = []
    if args.target == "camera":
        if args.param == "exposure":
            recs.append(tlv(CAM_EXPOSURE_US, u32(int(args.values[0]))))
        elif args.param == "gain":
            recs.append(tlv(CAM_GAIN, f32(float(args.values[0]))))
        elif args.param == "fps":
            recs.append(tlv(CAM_FPS, u32(int(args.values[0]))))
        elif args.param == "roi":
            x, y, w, h = [float(v) for v in args.values[:4]]
            vals = bytes([int(x * 100), int(y * 100), int(w * 100), int(h * 100)])
            recs.append(tlv(CAM_ROI, vals))
        else:
            sys.exit("未知 camera 参数: %s" % args.param)
    elif args.target == "encoder":
        if args.param == "bitrate":
            recs.append(tlv(ENC_BITRATE, u32(int(args.values[0]))))
        elif args.param == "gop":
            recs.append(tlv(ENC_GOP, u32(int(args.values[0]))))
        else:
            sys.exit("未知 encoder 参数: %s" % args.param)
    elif args.target == "network":
        if args.param == "fec":
            k = int(args.values[0])
            m = int(args.values[1])
            recs.append(tlv(NET_FEC_K, u16(k)))
            recs.append(tlv(NET_FEC_M, u16(m)))
        elif args.param == "fec_k":
            recs.append(tlv(NET_FEC_K, u16(int(args.values[0]))))
        elif args.param == "fec_m":
            recs.append(tlv(NET_FEC_M, u16(int(args.values[0]))))
        elif args.param == "fec_ratio":
            recs.append(tlv(NET_FEC_RATIO, u16(int(args.values[0]))))
        elif args.param == "mtu":
            recs.append(tlv(NET_UDP_MTU, u16(int(args.values[0]))))
        else:
            sys.exit("未知 network 参数: %s" % args.param)
    else:
        sys.exit("set 暂不支持 target: %s" % args.target)

    cmd = WRITE_PERSIST if args.persist else WRITE
    payload = bytes([target, cmd]) + b"".join(recs)
    d = build_datagram(TYPE_CTRL_SET, payload)
    send_and_recv(args.host, args.port, args.listen_port, [d],
                  timeout=args.timeout, label="CTRL_SET %s (%s)" % (args.target, args.param))
    print("已发送%s" % ("(持久化)" if args.persist else ""))


def cmd_capture(args):
    mode = int(args.mode)
    payload = bytes([TARGETS["camera"], WRITE]) + tlv(CAM_CAPTURE, bytes([mode]))
    d = build_datagram(TYPE_CTRL_SET, payload)
    send_and_recv(args.host, args.port, args.listen_port, [d],
                  timeout=args.timeout, label="capture mode=%d" % mode)
    print("已触发抓拍")


def cmd_reload(args):
    payload = bytes([TARGETS["camera"], RELOAD])
    d = build_datagram(TYPE_CTRL_SET, payload)
    send_and_recv(args.host, args.port, args.listen_port, [d],
                  timeout=args.timeout, label="RELOAD")
    print("已发送重载命令")


def main():
    parser = argparse.ArgumentParser(description="pifpv 天空端远程控制指令工具")
    parser.add_argument("--host", default="192.168.31.94", help="FPV 设备 IP (默认 192.168.31.94)")
    parser.add_argument("--port", type=int, default=5001, help="FPV 本地 UDP 端口 (默认 5001)")
    parser.add_argument("--listen-port", type=int, default=5000, help="本机监听端口接收应答 (默认 5000)")
    parser.add_argument("--timeout", type=float, default=2.0, help="等待应答超时秒数 (默认 2.0)")

    sub = parser.add_subparsers(dest="command", required=True)

    q = sub.add_parser("query", help="查询配置")
    q.add_argument("--target", required=True, choices=list(TARGETS.keys()))
    q.add_argument("--cfg", action="store_true", help="读配置文件(默认读内存)")
    q.add_argument("--tags", type=lambda s: int(s, 0), nargs="*", help="要查询的 tag 列表(空=全部)")
    q.set_defaults(func=cmd_query)

    s = sub.add_parser("set", help="设置参数")
    s.add_argument("--target", required=True, choices=["camera", "encoder", "network"])
    s.add_argument("param")
    s.add_argument("values", nargs="+")
    s.add_argument("--persist", action="store_true", help="持久化写回 config.txt")
    s.set_defaults(func=cmd_set)

    c = sub.add_parser("capture", help="触发抓拍")
    c.add_argument("mode", nargs="?", default="1", choices=["1", "2"], help="1=快速 2=全像素")
    c.set_defaults(func=cmd_capture)

    r = sub.add_parser("reload", help="重载配置文件")
    r.set_defaults(func=cmd_reload)

    args = parser.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
