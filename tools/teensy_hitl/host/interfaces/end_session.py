"""Close the current session while Simulink may still own the lockstep port."""
import binascii
import socket
import struct
import sys
import time


def packet(session, node, response=False):
    header = struct.pack("<2sBBBBBHII", b"\xa5\x5a", 2, 11 if response else 10,
                         0, node if response else 0, 0 if response else node,
                         0, session, 0xffffffff)
    return header + struct.pack("<H", binascii.crc_hqx(header[2:], 65535))


def finish(endpoint, session, count):
    assert endpoint in ("sil", "bench", "loopback") and 1 <= count <= 7 and session
    real = endpoint == "bench"
    host, board_port = ("192.168.10.1", 14551) if real else ("127.0.0.1", 24551)
    local_port = {"bench": 14552, "sil": 0, "loopback": 24550}[endpoint]
    peers = {(f"192.168.10.{9+i}" if real else f"127.0.0.{1+i}", board_port): i
             for i in range(1, count + 1)}
    mask = 0
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((host, local_port))
        sock.settimeout(.06)
        for _ in range(5):
            for addr, i in peers.items():
                sock.sendto(packet(session, i), addr)
            deadline = time.monotonic() + .08
            while peers and time.monotonic() < deadline:
                try:
                    raw, addr = sock.recvfrom(2048)
                except (TimeoutError, ConnectionResetError):
                    break
                if addr in peers and raw == packet(session, peers[addr], True):
                    mask |= 1 << (peers.pop(addr) - 1)
            if not peers:
                break
    return mask


if __name__ == "__main__":
    print(finish(sys.argv[1], int(sys.argv[2]), int(sys.argv[3])))
