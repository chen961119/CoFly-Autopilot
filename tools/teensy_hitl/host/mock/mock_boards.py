"""Configurable loopback-only CoFly V2 peers for RealTime HIL verification.
记录各会话提交拍数、退出掩码、故障注入丢包计数以及节点 A PREPARE 收到的 8 路遥控指令样本。
"""
import argparse
import os
import sys
import binascii
import json
import selectors
import socket
import struct
import time
from functools import cache
from pathlib import Path

HELLO, HELLO_ACK, PREPARE, PREPARED, PHASE, PHASE_ACK, RUN, RESULT, ERROR, ABORT, ABORTED, QUIESCE, QUIESCED, COMMIT, COMMITTED = range(1, 16)
ARM_UP, TX_UP, VERIFY_UP, ARM_DOWN, TX_DOWN, VERIFY_DOWN = range(1, 7)
PC = ("127.0.0.1", 24550)


def crc(payload):
    return binascii.crc_hqx(payload, 0xFFFF)


def encode(message, board, sid, step, body):
    packet = struct.pack("<BBBBBHII", 2, message, 0, board, 0, len(body), sid, step) + body
    return b"\xA5\x5A" + packet + struct.pack("<H", crc(packet))


def decode(raw, board):
    if len(raw) < 19 or raw[:2] != b"\xA5\x5A":
        raise ValueError("invalid frame header")
    version, message, flags, source, dest, length, sid, step = struct.unpack_from("<BBBBBHII", raw, 2)
    if (version, flags, source, dest, len(raw)) != (2, 0, 0, board, 19 + length):
        raise ValueError("invalid frame metadata")
    if crc(raw[2:-2]) != struct.unpack_from("<H", raw, len(raw) - 2)[0]:
        raise ValueError("invalid CRC")
    return message, sid, step, raw[17:-2]


def fingerprint(body):
    result = 2166136261
    for byte in body:
        result = ((result ^ byte) * 16777619) & 0xFFFFFFFF
    return result


def phase_reply(board, request):
    action, mask = request[:2]
    reply_buf = bytearray(36)
    reply_buf[0] = action
    if action == TX_UP:
        side = board % 2
        reply_buf[1] = reply_buf[2] = 1 << side
        struct.pack_into("<I", reply_buf, 8 + 4 * side, 310 + board)
        struct.pack_into("<H", reply_buf, 24 + 2 * side, 42)
    elif action == TX_DOWN:
        mask = 3 if board==1 else 1 << (board%2)
        reply_buf[1] = reply_buf[2] = mask
        for side in range(2):
            if mask & (1 << side):
                struct.pack_into("<I",reply_buf,8+4*side,400+2*(board-1)+side+1)
                struct.pack_into("<H",reply_buf,24+2*side,48)
    elif action in (VERIFY_UP, VERIFY_DOWN):
        reply_buf[3] = mask
        reply_buf[16:24] = request[4:12]
        for side in range(2):
            if mask & (1 << side):
                length = 42 if action == VERIFY_UP else 48
                struct.pack_into("<H", reply_buf, 28 + 2 * side, length)
                struct.pack_into("<H", reply_buf, 32 + 2 * side, length)
    return reply_buf


def pwm(board, step):
    offset = step % 17 - 8
    return (
        1490 + 7 * board + offset,
        1516 - 9 * board - offset,
        1480 + 10 * board + offset,
        1640 + 7 * board + offset,
        1500 + 2 * board,
    )


@cache
def flexible_trim_pwm(count):
    # TonyAircraft header stores trim thrust, trim angle and full thrust.
    case = Path(__file__).resolve().parents[2] / "plants" / "flexible" / "data" / f"case{count}.bin"
    with case.open("rb") as stream:
        *_, trim, _angle, limit = struct.unpack("<10d", stream.read(80))
    # Mock throttle uses the positive half of the 1000/1500/2000 profile.
    return round(1500 + 500 * trim / limit)


def reply(board, message, step, payload, mode="preset", count=3):
    if message == HELLO:
        limits = (1000,) * 5 + (2000,) * 5 + (1500,) * 5 + (0,)
        return HELLO_ACK, struct.pack(
            "<8I16H", 2000, 0x43460003, 10000, count, 0, 0x26102804, 3, board, *limits
        )
    if message == QUIESCE:
        return QUIESCED, struct.pack("<I", 10000)
    if message == PREPARE:
        if struct.unpack_from("<I", payload, 60)[0] != 1:
            raise ValueError("missing virtual PWM permit")
        return PREPARED, struct.pack("<I", fingerprint(payload))
    if message == PHASE:
        return PHASE_ACK, phase_reply(board, payload)
    if message == RUN:
        values = pwm(board, step) if mode == "preset" else [1500, 1500, 1500, flexible_trim_pwm(count), 1500]
        if mode == "pulse" and step < 4:
            values[(board-1)%3] += 2
            values[3] += 1
        return RESULT, struct.pack("<6H", *values, 0)
    if message == COMMIT:
        return COMMITTED, b""
    if message == ABORT:
        return ABORTED, b""
    raise ValueError(f"unexpected request type {message}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--max-sessions", type=int, default=8)
    parser.add_argument("--fault-session", type=int, default=0)
    parser.add_argument("--fault-step", type=int, default=4)
    parser.add_argument("--timeout", type=float, default=240.0)
    parser.add_argument("--ready-file", type=Path, default=None)
    parser.add_argument("--mode", choices=("preset","trim","pulse","flexible-suite"), default="preset")
    cfg = parser.parse_args()
    root=Path(__file__).resolve().parents[2]
    sys.path.insert(0,str(root/'scripts'))
    from aircraft_count import aircraft_count, HEADER
    header=HEADER
    if (os.getenv('COFLY_VERIFY_HEADER')=='1' and Path.cwd().parent==root/'runs'
            and Path.cwd()==Path(os.getenv('COFLY_RUN',''))):
        header=Path.cwd()/'aircraft_config.h'
    cfg.count=aircraft_count(header=header)

    sel = selectors.DefaultSelector()
    commits = {}
    aborts = {}
    radio_samples = {}
    dropped = 0
    try:
        for board in range(1, cfg.count+1):
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.bind((f"127.0.0.{board + 1}", 24551))
            sel.register(sock, selectors.EVENT_READ, board)
        if cfg.ready_file is not None:
            cfg.ready_file.write_text("READY", encoding="utf-8")
        print(f"READY: {cfg.count} RT loopback UDP peers", flush=True)

        limit = time.monotonic() + cfg.timeout
        while time.monotonic() < limit:
            for key, _ in sel.select(0.05):
                sock, board = key.fileobj, key.data
                raw, sender = sock.recvfrom(148)
                if sender != PC:
                    raise ValueError(f"unexpected PC endpoint {sender}")
                message, sid, step, payload = decode(raw, board)

                if message==HELLO and struct.unpack("<4I",payload)!=(2000,0x43460003,10000,cfg.count):
                    raise ValueError("HELLO contract/count mismatch")
                if message == PREPARE and board == 1:
                    if step in (0, 249, 500, 1250, 2499):
                        rc8 = list(struct.unpack_from("<8f", payload, 28))
                        radio_samples.setdefault(str(sid), {})[str(step)] = rc8

                if message == COMMIT:
                    if cfg.fault_session > 0 and sid == cfg.fault_session and board == cfg.count and step == cfg.fault_step:
                        dropped += 1
                        continue
                    counts = commits.setdefault(str(sid), [0]*cfg.count)
                    if step > counts[board-1]:
                        raise ValueError("commit skipped a step")
                    counts[board-1] = max(counts[board-1], step+1)
                elif message == ABORT:
                    aborts.setdefault(str(sid), set()).add(board)

                mode = cfg.mode
                if mode == "flexible-suite":
                    mode = "pulse" if sid in (77777,77778) else "trim"
                kind, body = reply(board, message, step, payload, mode, cfg.count)
                sock.sendto(encode(kind, board, sid, step, body), PC)

            done_sessions = sum(1 for nodes in aborts.values() if len(nodes) == cfg.count)
            if done_sessions >= cfg.max_sessions:
                break
    finally:
        cfg.output.parent.mkdir(parents=True, exist_ok=True)
        cfg.output.write_text(
            json.dumps(
                {
                    "mode": cfg.mode, "count": cfg.count,
                    "commits": commits,
                    "abort_nodes": {sid: sorted(nodes) for sid, nodes in aborts.items()},
                    "radio_samples_board_A": radio_samples,
                    "withheld_commit_replies": dropped,
                },
                indent=2,
            ),
            encoding="utf-8",
        )
        for key in list(sel.get_map().values()):
            key.fileobj.close()
        sel.close()


if __name__ == "__main__":
    main()
