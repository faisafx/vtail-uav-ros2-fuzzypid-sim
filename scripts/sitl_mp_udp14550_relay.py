"""Wait for ArduPlane SITL TCP 5760 and relay raw MAVLink <-> Windows UDP 14550
so Mission Planner AutoConnect (Enabled=True on UDP 14550) connects automatically.
"""

import socket
import sys
import time


def connect_tcp_wait(host: str, port: int, timeout_s: float = 45.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.settimeout(1.5)
        try:
            s.connect((host, port))
            s.setblocking(False)
            return s
        except OSError:
            s.close()
            time.sleep(0.4)
    return None


def main():
    tcp_sock = connect_tcp_wait("127.0.0.1", 5760, timeout_s=45.0)
    if tcp_sock is None:
        print("[MP-RELAY] Timeout waiting for SITL TCP 127.0.0.1:5760", file=sys.stderr)
        return 1

    udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    if hasattr(socket, "SIO_UDP_CONNRESET"):
        try:
            udp_sock.ioctl(socket.SIO_UDP_CONNRESET, False)
        except OSError:
            pass
    # Bind ephemeral port; sendto -> 127.0.0.1:14550 where Mission Planner AutoConnect listens!
    udp_sock.bind(("127.0.0.1", 0))
    udp_sock.setblocking(False)
    mp_target = ("127.0.0.1", 14550)
    print(f"[MP-RELAY] Active: TCP 127.0.0.1:5760 <-> UDP {mp_target[0]}:{mp_target[1]} (AutoConnect)", flush=True)

    try:
        while True:
            did_work = False
            try:
                data = tcp_sock.recv(4096)
                if data == b"":
                    print("[MP-RELAY] SITL TCP 5760 closed, exiting.", flush=True)
                    break
                if data:
                    udp_sock.sendto(data, mp_target)
                    did_work = True
            except BlockingIOError:
                pass
            except OSError:
                break

            try:
                udata, addr = udp_sock.recvfrom(4096)
                if udata:
                    mp_target = addr
                    tcp_sock.sendall(udata)
                    did_work = True
            except BlockingIOError:
                pass
            except OSError:
                pass

            if not did_work:
                time.sleep(0.005)
    finally:
        tcp_sock.close()
        udp_sock.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
