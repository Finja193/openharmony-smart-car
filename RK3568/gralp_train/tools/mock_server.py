"""Mock TCP 服务器（端口 5678）：接收 App 发来的车控命令并记录。
用于交接文档 §7.4 的 Mock TCP 集成测试（不连真车）。

用法: python tools/mock_server.py --port 5678 --log reports/mock_tcp.log
"""
from __future__ import annotations

import argparse
import socket
import sys
import time

CMD_NAMES = {'0': '前进', '1': '后退', '2': '左转', '3': '右转', '4': '停止', 'q': '采样'}


def log(path: str, line: str) -> None:
    ts = time.strftime('%H:%M:%S')
    s = f'{ts} {line}'
    print(s, flush=True)
    with open(path, 'a', encoding='utf-8') as f:
        f.write(s + '\n')


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=5678)
    ap.add_argument('--log', default='reports/mock_tcp.log')
    args = ap.parse_args()
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(('0.0.0.0', args.port))
    srv.listen(4)
    log(args.log, f'MOCK LISTEN {args.port}')
    while True:
        conn, addr = srv.accept()
        log(args.log, f'connected {addr[0]}:{addr[1]}')
        conn.settimeout(1.0)
        buf = ''
        try:
            while True:
                try:
                    data = conn.recv(64)
                except socket.timeout:
                    continue
                if not data:
                    break
                text = data.decode('utf-8', 'ignore')
                for ch in text:
                    if ch in '\r\n':
                        continue
                    name = CMD_NAMES.get(ch, '?')
                    log(args.log, f'CMD {ch!r} {name}')
                    buf += ch
        except Exception as e:  # noqa: BLE001
            log(args.log, f'error {e}')
        finally:
            conn.close()
            log(args.log, 'disconnected')


if __name__ == '__main__':
    main()
