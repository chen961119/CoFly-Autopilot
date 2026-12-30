"""Loopback transport for the native CoFly flight code. One DLL image per aircraft."""
import argparse
import ctypes as ct
import json
import os
from pathlib import Path
import selectors
import socket
import time
from contextlib import ExitStack

ROOT = Path(__file__).resolve().parents[2]
PC = ('127.0.0.1', 24550)
MAX_FRAME = 147
ERROR, ABORTED, COMMITTED, PARAM_ACK = 9, 11, 15, 17


class Node:
    def __init__(self, board, count, sock):
        self.socket = sock
        sock.bind((f'127.0.0.{board + 1}', 24551))
        self.lib = lib = ct.CDLL(str(ROOT / 'build/sil' / f'n{count}' / f'node_{board}.dll'))
        lib.sil_init.argtypes = [ct.c_int, ct.c_int]
        lib.sil_port.argtypes = [ct.c_int]
        lib.sil_port.restype = ct.c_void_p
        lib.sil_link.argtypes = [ct.c_int, ct.c_void_p]
        lib.sil_link.restype = None
        lib.sil_exchange_v3.argtypes = [ct.c_char_p, ct.c_uint, ct.c_uint32, ct.c_void_p, ct.c_uint]
        lib.sil_cycles.argtypes = []
        lib.sil_cycles.restype = ct.c_uint32
        trial = os.environ.get('COFLY_SIL_IBS')
        if trial and board == 1:
            common, opposing, damping = trial.split(',')
            lib.sil_ibs_trial.argtypes = [ct.c_float, ct.c_float, ct.c_int]
            if not lib.sil_ibs_trial(float(common), float(opposing), int(damping)):
                raise ValueError(f'Invalid IBS trial {trial!r}')
        if lib.sil_init(board, count) != board:
            raise RuntimeError(f'Cannot initialize SIL node {board} for {count} aircraft. Run buildHIL.')
        self.output = ct.create_string_buffer(1024)
        self.stats = dict(board=board, commits=0, parameter_acks=0, errors=[], aborted=False)
        if trial and board == 1:
            self.stats['ibs_trial'] = trial

    def exchange(self, packet=b'', peer=PC):
        # Wall time only governs protocol timeouts. hil_clock.cpp owns logical time.
        size = self.lib.sil_exchange_v3(packet, len(packet), time.monotonic_ns() // 1_000_000, self.output, len(self.output))
        if size == 0:
            return False
        if not 0 < size <= len(self.output):
            raise RuntimeError(f'Invalid SIL response size {size}')
        reply = self.output.raw[:size]
        kind = reply[3]
        if kind == ABORTED:
            self.stats['aborted'] = True
        elif kind == COMMITTED:
            self.stats['commits'] += 1
        elif kind == PARAM_ACK:
            self.stats['parameter_acks'] += 1
        elif kind == ERROR:
            self.stats['errors'].append(reply.hex())
        self.socket.sendto(reply, peer)
        return True


def serve(count, ready_file, output):
    with ExitStack() as resources:
        sel = resources.enter_context(selectors.DefaultSelector())
        nodes = {}
        for board in range(1, count + 1):
            sock = resources.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
            node = nodes[board] = Node(board, count, sock)
            sel.register(sock, selectors.EVENT_READ, node)
            if board > 1:
                # A-B-D-F on the left, A-C-E-G on the right.
                parent = nodes[max(1, board - 2)].lib
                side = board % 2
                parent.sil_link(side, node.lib.sil_port(1 - side))
                node.lib.sil_link(1 - side, parent.sil_port(side))
        ready_file.write_text('READY', encoding='ascii')
        pending = set()
        last_rx = time.monotonic()
        try:
            while not all(node.stats['aborted'] for node in nodes.values()):
                for key, _ in sel.select(0.001 if pending else 0.1):
                    node = key.data
                    packet, sender = node.socket.recvfrom(65535)
                    # Simulink owns its regular port until after StopFcn. Only a
                    # local ABORT for this SID may arrive from a temporary port.
                    stop = (sender[0] == PC[0] and len(packet) == 19 and packet[3] == 10)
                    if (sender != PC and not stop) or not 0 < len(packet) <= MAX_FRAME:
                        continue
                    last_rx = time.monotonic()
                    if node.exchange(packet, sender):
                        pending.discard(node)
                    else:
                        pending.add(node)
                for node in tuple(pending):
                    if node.exchange():
                        pending.remove(node)
                if time.monotonic() - last_rx > 3600:
                    raise TimeoutError('SIL idle timeout')
        finally:
            for node in nodes.values():
                node.stats['cycles'] = node.lib.sil_cycles()
            output.write_text(json.dumps([n.stats for n in nodes.values()], indent=2), encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--ready-file', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--count', type=int, required=True)
    args = parser.parse_args()
    serve(args.count, args.ready_file, args.output)
