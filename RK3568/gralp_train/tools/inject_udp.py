"""向 RK3568 App 注入真实格式 UDP 8888 帧（Mock 地图），用于 Mock TCP 集成测试。

模拟 Hi3861 的扫描与 UDP 上报：13 方向 0..180 循环，dist 按走廊形状给出。
用法: python tools/inject_udp.py --target 192.168.1.202 --port 8888 --seconds 40
"""
from __future__ import annotations

import argparse
import json
import math
import socket
import time

# 13 个方向的固定距离（cm）：中间远、两侧近的走廊/房间形态（前方开阔）
DIST_BY_ANGLE = {0: 90, 15: 120, 30: 150, 45: 170, 60: 190, 75: 200, 90: 210,
                 105: 200, 120: 190, 135: 170, 150: 150, 165: 120, 180: 90}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--target', default='192.168.1.202')
    ap.add_argument('--port', type=int, default=8888)
    ap.add_argument('--seconds', type=int, default=40)
    ap.add_argument('--interval', type=float, default=0.42)
    args = ap.parse_args()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    angles = [0, 30, 60, 90, 120, 150, 180, 150, 120, 90, 60, 30]
    t0 = time.time()
    seq = 0
    idx = 0
    while time.time() - t0 < args.seconds:
        seq += 1
        ang = angles[idx % len(angles)]
        idx += 1
        dist = float(DIST_BY_ANGLE[ang]) + 1.5 * math.sin(seq * 0.7)
        ts = int((time.time() - t0) * 1000)
        msg = {
            'v': 1, 'dev': 'hi3861', 'seq': seq, 'ts': ts,
            'airT': 24.5, 'airH': 52.0, 'surfT': 25.0, 'lux': 300, 'flag': 7,
            'press': 1013.0, 'dist': round(dist, 1), 'ir_l': 1, 'ir_r': 1,
            'servo_deg': ang,
        }
        sock.sendto(json.dumps(msg, separators=(',', ':')).encode(), (args.target, args.port))
        print(f'sent seq={seq} angle={ang} dist={dist:.1f}', flush=True)
        time.sleep(args.interval)
    sock.close()


if __name__ == '__main__':
    main()
