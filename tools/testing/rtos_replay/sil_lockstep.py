"""Replay the lockstep protocol against the compiled SIL nodes, without sockets."""
from binascii import crc_hqx, crc32
import ctypes as ct
from pathlib import Path
import struct
import sys

if not __debug__:
    raise RuntimeError("Run without -O to enable the replay assertions")

root = Path(__file__).resolve().parents[2] / 'teensy_hitl'
sys.path.insert(0, str(root / 'scripts'))
from aircraft_count import aircraft_count

NO_STEP = 0xffffffff
HELLO, PREPARE, PHASE, RUN, ABORT, QUIESCE, COMMIT = 1, 3, 5, 7, 10, 12, 14
ARM_UP, TX_UP, VERIFY_UP, ARM_DOWN, TX_DOWN, VERIFY_DOWN = range(1, 7)


class Board:
    def __init__(self, directory, node, count):
        self.id, self.stamp = node, 0
        self.dll = lib = ct.CDLL(str(directory / f'node_{node}.dll'))
        lib.sil_port.restype = ct.c_void_p
        lib.sil_link.argtypes = [ct.c_int, ct.c_void_p]
        lib.sil_link.restype = None
        lib.sil_exchange_v3.argtypes = [ct.c_char_p, ct.c_uint, ct.c_uint32, ct.c_void_p, ct.c_uint]
        assert lib.sil_init(node, count) == node

    def send(self, kind, payload=b'', step=NO_STEP):
        header = struct.pack('<7BHII', 0xa5, 0x5a, 2, kind, 0, 0, self.id, len(payload), self.session, step)
        data = header + payload
        data += struct.pack('<H', crc_hqx(data[2:], 0xffff))
        output = ct.create_string_buffer(1024)
        for _ in range(8):
            self.stamp += 1
            n = self.dll.sil_exchange_v3(data, len(data), self.stamp, output, len(output))
            if n:
                break
            data = b''
        reply = output.raw[:n]
        assert n >= 19 and reply[3] == kind + 1, (self.id, step, kind, payload.hex(), reply.hex())
        assert crc_hqx(reply[2:-2], 0xffff) == int.from_bytes(reply[-2:], 'little')
        return reply[17:-2]

    def phase(self, action, step, mask=0, hashes=(0, 0)):
        payload = struct.pack('<BB2xII4x', action, mask, *hashes)
        reply = self.send(PHASE, payload, step)
        assert reply[0] == action and not any(reply[4:8])
        if action in (TX_UP, TX_DOWN):
            assert self.send(PHASE, payload, step) == reply
            assert reply[1] == reply[2] != 0  # no per-link time throttling
            frame_bytes = 42 if action == TX_UP else 48
            for side, n in enumerate(struct.unpack_from('<HH', reply, 24)):
                assert n == (frame_bytes if reply[2] & (1 << side) else 0)
        if action in (VERIFY_UP, VERIFY_DOWN):
            frame_bytes = 42 if action == VERIFY_UP else 48
            for side, n in enumerate(struct.unpack_from('<HH', reply, 28)):
                assert n == (frame_bytes if mask & (1 << side) else 0)
            assert reply[28:32] == reply[32:36]
            assert reply[3] == mask and struct.unpack_from('<II', reply, 16) == hashes
        return struct.unpack_from('<II', reply, 8)


def replay(nodes, session, steps, profiles=None):
    count = len(nodes)
    levels = [nodes[i:i+2] for i in range(1, count, 2)]
    def parents(level):
        return [nodes[0]] if level == 0 else levels[level - 1]

    for b in nodes:
        b.session = session
        info = b.send(HELLO, struct.pack('<4I', 2000, 0x43460003, 10000, count))
        if profiles:
            profile = profiles[b.id - 1]
            for offset in range(0, len(profile), 124):
                payload = struct.pack('<I124s', len(profile), profile[offset:offset+124])
                info = b.send(16, payload, offset)
            assert struct.unpack_from('<I', info, 24)[0] & 128  # VirtualActive
        b.locked = info[52:62]
        b.send(QUIESCE)
    trace = []
    for k in range(steps):
        for b in nodes:
            state = struct.pack('<15fI', b.id, 2, 3, k * .1, .1, .2, 14, 1600, 1350, 1700, 1550,
                                1500, 1500, 1500, 1500, int(k != 0) | (2 if b.id == 1 else 0))
            assert b.send(PREPARE, state, k) == b.send(PREPARE, state, k)
        # One real 42-byte status frame per side and per step, tip to root.
        for d in reversed(range(len(levels))):
            for p in parents(d):
                p.phase(ARM_UP, k)
            hashes = [b.phase(TX_UP, k)[i] for i, b in enumerate(levels[d])]
            for i, p in enumerate(parents(d)):
                h = tuple(hashes) if d == 0 else (hashes[0], 0) if i == 0 else (0, hashes[1])
                p.phase(VERIFY_UP, k, 3 if d == 0 else 1 << i, h)

        def run(b):
            result = b.send(RUN, step=k)
            assert b.send(RUN, step=k) == result
            assert b.dll.sil_cycles() == k + 1
            assert b.dll.sil_mixer_time_us() == k * 2000
            assert int.from_bytes(result[10:], 'little') == int(k == 0)
            if not k:
                assert result[:10] == b.locked
            trace.append(result)

        run(nodes[0])
        # The master publishes new commands. Relays forward them before RUN.
        for d, level in enumerate(levels):
            for b in level:
                b.phase(ARM_DOWN, k)
            hashes = [p.phase(TX_DOWN, k) for p in parents(d)]
            for i, b in enumerate(level):
                value = hashes[0 if d == 0 else i][i]
                b.phase(VERIFY_DOWN, k, 1 << i, (value, 0) if i == 0 else (0, value))
        for b in nodes[1:]:
            run(b)
        for b in nodes:
            row = b.send(COMMIT, step=k)
            assert row == b.send(COMMIT, step=k)
            if k % 10 == 0:
                assert len(row) > 512 and struct.unpack_from('<I', row)[0] == k * 2000
            else:
                assert not row
    for b in nodes:
        b.send(ABORT)
    assert any(result[:10] != nodes[0].locked for result in trace[count::count])
    return trace


def check_integral_migration(nodes, steps):
    # Use the real per-aircraft profiles and virtual-file parser. Legacy rows
    # come first so the loader must also handle gains appearing after them.
    gains = {b'Ki_roll_angle', b'Ki_roll_rate', b'Ki_pitch_angle',
             b'Ki_pitch_rate', b'Ki_FLAP_RATE', b'Ki_airspeed'}
    profiles = [(root / 'plants/flexible/params' / name / 'params.cfg').read_bytes()
                for name in 'ABC']

    # Match the Run callback: edited files may still carry the previous CRC.
    def refresh(profile):
        body = profile.replace(b'\r\n', b'\n').split(b'\nCRC32=')[0].rstrip(b'\n') + b'\n'
        return body + b'CRC32=%08x\n' % crc32(body)

    profiles = [refresh(p) for p in profiles]

    def convert(profile, switch):
        header, count, *rows, footer = profile.splitlines()
        assert count == b'COUNT=%d' % len(rows)
        assert footer == b'CRC32=%08x' % crc32(profile[:-15])
        assert all(not row.startswith(b'integralControlEnabled:') for row in rows)
        if switch is None:
            rows = [row.split(b'=')[0] + b'=0' if row.split(b':')[0] in gains else row
                    for row in rows]
        else:
            rows.insert(0, b'integralControlEnabled:int=%d' % switch)
        body = b'\n'.join([header, b'COUNT=%d' % len(rows), *rows, b''])
        return body + b'CRC32=%08x\n' % crc32(body)

    def run(session, switch):
        return replay(nodes, session, steps, [convert(p, switch) for p in profiles])

    current = replay(nodes, 125, steps, profiles)
    assert current == run(126, 1)
    disabled = run(127, 0)
    assert disabled == run(128, None)
    assert current != disabled
    print('OK flexible profiles: legacy on matches current, off matches six zero gains')


def check(directory, count, steps=100):
    nodes = [Board(directory, i, count) for i in range(1, count + 1)]
    for b in nodes[1:]:
        parent = nodes[max(0, b.id - 3)]
        side = b.id % 2
        parent.dll.sil_link(side, b.dll.sil_port(1 - side))
        b.dll.sil_link(1 - side, parent.dll.sil_port(side))
    first = replay(nodes, 123, steps)
    assert first == replay(nodes, 124, steps)
    if count == 3:
        check_integral_migration(nodes, steps)
    print(f'OK SIL count={count}: 2 sessions x {steps} steps, identical PWM and no duplicate runs')


if __name__ == '__main__':
    n = aircraft_count()
    check(root / 'build/sil' / f'n{n}', n)
