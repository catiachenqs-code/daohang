#!/usr/bin/env python3
"""VM 回环 TCP 健康检查：小包 + 大包（64KB，模拟 zmq 帧）双向收发。"""
import socket
import threading

srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(("127.0.0.1", 0))
srv.listen(1)
port = srv.getsockname()[1]

received = {}

def server():
    conn, _ = srv.accept()
    received["small"] = conn.recv(1024)
    received["big"] = b""
    while len(received["big"]) < 65536:
        chunk = conn.recv(65536 - len(received["big"]))
        if not chunk:
            break
        received["big"] += chunk
    conn.sendall(b"ACK")
    conn.close()

t = threading.Thread(target=server, daemon=True)
t.start()

c = socket.create_connection(("127.0.0.1", port), timeout=5)
c.sendall(b"hello")
c.sendall(b"x" * 65536)
c.settimeout(5)
ack = c.recv(64)
c.close()
t.join(timeout=5)

ok_small = received.get("small") == b"hello"
ok_big = len(received.get("big", b"")) == 65536
ok_ack = ack == b"ACK"
print(f"小包: {'OK' if ok_small else 'FAIL'}  大包64KB: {'OK' if ok_big else 'FAIL'}  回执: {'OK' if ok_ack else 'FAIL'}")
import subprocess
print(subprocess.run(["ip", "link", "show", "lo"], capture_output=True, text=True).stdout.strip())
print(subprocess.run(["ip", "addr", "show", "eth0"], capture_output=True, text=True).stdout.strip().split("\n")[1:3] or "no eth0")
