#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""DCA1000 网络连通性探针（只用标准库，不需要雷达/相机在跑）。

背景：上位机给 DCA1000 发 UDP 命令（192.168.33.180:4096），DCA 必须回一帧
「同码 + len=0」的应答；收不到应答时数据也基本不会来。这个脚本不碰雷达板，
只验证 PC ↔ DCA 这条 UDP 链路，用来区分：
  · 程序问题（脚本能收到 ACK，但上位机收不到）
  · 环境问题（脚本也收不到：网卡 IP / 防火墙 / 网线 / DCA 电源或 IP）

用法（先完全关闭采集程序，避免 4096 端口被两个进程共享）：
  python tools\\dca_ping.py
  python tools\\dca_ping.py --local-ip 192.168.33.30 --dca-ip 192.168.33.180
  python tools\\dca_ping.py --command 0x0001      # 换一条命令再试

退出码：0 = 收到 ACK；1 = 未收到；2 = 本机绑定失败（IP 不在网卡上）。

注意：0x0001 / 0x0009 会复位 DCA（复位本身无害，但请确保没有在录数据）。
"""
import argparse
import socket
import struct
import sys
import time

HEADER = b"\x5a\xa5"
TAIL = b"\xaa\xee"


def frame(cmd, body=b""):
    return (HEADER + struct.pack("<H", cmd) + struct.pack("<H", len(body))
            + body + TAIL)


def main():
    ap = argparse.ArgumentParser(description="DCA1000 UDP 应答探针")
    ap.add_argument("--local-ip", default="192.168.33.30",
                    help="本机接 DCA 的网卡 IP（默认 192.168.33.30）")
    ap.add_argument("--dca-ip", default="192.168.33.180",
                    help="DCA1000 的 IP（默认 192.168.33.180）")
    ap.add_argument("--port", type=int, default=4096, help="命令端口（默认 4096）")
    ap.add_argument("--command", default="0x0009",
                    help="探测命令码（默认 0x0009；可试 0x0001）")
    ap.add_argument("--count", type=int, default=3, help="发送次数（默认 3）")
    ap.add_argument("--timeout", type=float, default=0.4,
                    help="每次等待应答的时长秒（默认 0.4）")
    args = ap.parse_args()
    cmd = int(args.command, 0)
    if not (0 <= cmd <= 0xFFFF):
        sys.exit("命令码超出 0..0xFFFF")

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.bind((args.local_ip, args.port))
    except OSError as e:
        print("绑定 %s:%d 失败：%s" % (args.local_ip, args.port, e))
        print("→ 本机没有这块网卡的 IP。先运行 tools\\DcaNetworkSetup.exe，"
              "或检查这块以太网是否是 192.168.33.30/24。")
        print("   （若程序还开着，也会占用 4096；先彻底退出程序再试）")
        return 2
    sock.settimeout(args.timeout)

    pkt = frame(cmd)
    print("本机 %s:%d → DCA %s:%d，命令 0x%04x（%d B）"
          % (args.local_ip, args.port, args.dca_ip, args.port, cmd, len(pkt)))
    got = 0
    for i in range(args.count):
        try:
            sock.sendto(pkt, (args.dca_ip, args.port))
        except OSError as e:
            print("  第 %d 次发送失败：%s" % (i + 1, e))
            continue
        matched = False
        deadline = time.time() + args.timeout
        while time.time() < deadline:
            try:
                data, src = sock.recvfrom(2048)
            except socket.timeout:
                break
            except OSError as e:
                print("  接收失败：%s" % e)
                break
            ok = (len(data) >= 6 and data[0] == 0x5A and data[1] == 0xA5)
            code = struct.unpack_from("<H", data, 2)[0] if len(data) >= 4 else -1
            print("  第 %d 次收到 %s 的 %d B：header=%s code=0x%04x %s"
                  % (i + 1, src[0], len(data),
                     "ok" if ok else "非 DCA 帧",
                     code, "（匹配）" if code == cmd else "（不匹配）"))
            if ok and code == cmd:
                matched = True
                got += 1
                break
        if matched:
            print("  第 %d 次：OK" % (i + 1))
        else:
            print("  第 %d 次：窗口内没有匹配的应答" % (i + 1))
        time.sleep(0.1)

    sock.close()
    if got:
        print("结果：收到 %d 次匹配 ACK —— PC<->DCA 的 UDP 链路正常。" % got)
        print("      若上位机仍显示“DCA 命令无回应”，检查是否有另一个程序实例"
              "也在绑定 4096（旧进程/调试工具）。")
        return 0
    print("结果：没有收到 ACK —— 问题在 PC<->DCA 链路，与采集程序版本无关。按顺序查：")
    print("  1) Windows 防火墙：放行 python.exe 与 bin\\RadarSystemLiteCore.exe"
          "（专用+公用），或临时关闭防火墙复测；")
    print("  2) ipconfig：接 DCA 的以太网必须是 %s/24；" % args.local_ip)
    print("     ping %s 应能通；" % args.dca_ip)
    print("  3) 网线插在 DCA 的以太网口、DCA 已上电（默认 IP %s）；" % args.dca_ip)
    print("  4) 没有第二个实例占着 4096：netstat -ano | findstr :4096")
    return 1


if __name__ == "__main__":
    sys.exit(main())
