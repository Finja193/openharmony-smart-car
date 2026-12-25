#!/usr/bin/env python3
"""模拟小车发送数据帧，用于在没有小车/没有 3861 时联调 RK3568 侧。

帧格式与 App 现有 UDP 8888 JSON 流一致；除 8 个环境场外，还附带地图（超声波/循迹）
字段：dist（cm）、ir_l/ir_r（0=黑线，1=白）、servo_deg（0..180，15° 步进）。

用法：
    python sim_sender.py --host 192.168.1.50 --port 8888 --rate 1 --seconds 120
    python sim_sender.py --host <RK3568_IP> --port 8888 --seconds 0   # 一直发
    python sim_sender.py --host <RK3568_IP> --port 8888 --rate 5 --seconds 0  # AI 接管联调（高频地图帧）
"""
import argparse
import json
import math
import random
import socket
import time


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8888)
    ap.add_argument("--rate", type=float, default=1.0, help="帧率 Hz")
    ap.add_argument("--seconds", type=float, default=60.0, help="持续秒数，0=一直发")
    ap.add_argument("--noise", type=float, default=0.15)
    ap.add_argument("--dev", default="sim01")
    args = ap.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    if args.host == "broadcast":
        args.host = "255.255.255.255"

    interval = 1.0 / max(args.rate, 0.01)
    seq = 0
    t0 = time.time()
    period = 1.0 / max(args.rate, 0.01)

    print(f"sending to {args.host}:{args.port} at {args.rate} Hz ...")
    try:
        while True:
            if args.seconds > 0 and (time.time() - t0) > args.seconds:
                break
            seq += 1
            air_t = 24.0 + 4.0 * math.sin(seq * period / 20.0) + random.gauss(0, args.noise)
            air_h = 55.0 + 10.0 * math.sin(seq * period / 30.0 + 1.0) + random.gauss(0, 0.5)
            lux = 400.0 + 80.0 * math.sin(seq * period / 25.0)
            angle = ((seq - 1) % 13) * 15
            dist = 70.0 + angle * 0.9 + 10.0 * math.sin(seq * 0.7) + random.gauss(0, args.noise * 4)
            phase = (seq - 1) % 6
            ir_l = 0 if phase in (0, 1, 5) else 1
            ir_r = 0 if phase in (0, 3, 5) else 1
            frame = {
                "v": 1,
                "dev": args.dev,
                "seq": seq,
                "ts": int(time.time() * 1000),
                "airT": round(air_t, 2),
                "airH": round(air_h, 2),
                "surfT": -999.0,
                "lux": round(lux, 1),
                "flag": 3 | 8 | 16,
                "dist": round(max(1.0, dist), 1),
                "ir_l": ir_l,
                "ir_r": ir_r,
                "servo_deg": angle,
            }
            sock.sendto(json.dumps(frame).encode("utf-8"), (args.host, args.port))
            if seq % 10 == 0:
                print(f"  seq={seq} airT={frame['airT']} airH={frame['airH']} "
                      f"dist={frame['dist']} angle={angle} ir={ir_l}{ir_r}")
            time.sleep(interval)
    except KeyboardInterrupt:
        print("\nstopped")
    finally:
        sock.close()
    print(f"sent {seq} frames")


if __name__ == "__main__":
    main()
