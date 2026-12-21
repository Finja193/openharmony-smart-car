import socket
import time
import argparse

parser = argparse.ArgumentParser()
parser.add_argument('--ip', default='0.0.0.0')
parser.add_argument('--port', type=int, default=8888)
parser.add_argument('--timeout', type=int, default=10)
args = parser.parse_args()

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
sock.settimeout(args.timeout)
sock.bind((args.ip, args.port))

print(f'UDP listening on {args.ip}:{args.port} ...')
count = 0
start = time.time()

try:
    while True:
        data, addr = sock.recvfrom(4096)
        count += 1
        now = time.time() - start
        print(f'#{count:03d} [{now:8.2f}s] from {addr[0]}:{addr[1]}  {data.decode(errors="replace")}')
except socket.timeout:
    print(f'Timeout after {args.timeout}s, received {count} packet(s).')
