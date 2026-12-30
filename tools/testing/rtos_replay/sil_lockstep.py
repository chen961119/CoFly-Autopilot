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
        self.id, self.stamp, self.count = node, 0, count
        self.dll = lib = ct.CDLL(str(directory / f'node_{node}.dll'))
        lib.sil_can_endpoint.restype = ct.c_void_p
        lib.sil_can_attach.argtypes = [ct.c_int, ct.c_void_p]
        lib.sil_can_attach.restype = None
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

    def phase(self, action, step, mask=0, hashes=(0,) * 6):
        payload = struct.pack('<BB2x6I', action, mask, *hashes)
        reply = self.send(PHASE, payload, step)
        assert reply[0] == action and not any(reply[4:6])
        if action in (TX_UP, TX_DOWN):
            assert self.send(PHASE, payload, step) == reply
            assert reply[1] == reply[2] != 0
            assert struct.unpack_from('<H', reply, 6)[0] == (24 if self.count != 3 and action in (TX_UP, VERIFY_UP) else 32)
        if action in (VERIFY_UP, VERIFY_DOWN):
            assert struct.unpack_from('<H', reply, 6)[0] == (24 if self.count != 3 and action in (TX_UP, VERIFY_UP) else 32)
            assert reply[3] == mask and struct.unpack_from('<6I', reply, 8) == hashes
        return struct.unpack_from('<6I', reply, 8)


def replay(nodes, session, steps, profiles=None):
    count = len(nodes)
    for b in nodes:
        b.session = session
        info = b.send(HELLO, struct.pack('<4I', 2000, 0x43460004, 10000, count))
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
        if count > 1:
            for b in nodes:
                b.phase(ARM_UP, k)
            hashes = [0] * 6
            for i, b in enumerate(nodes[1:]):
                hashes[i] = b.phase(TX_UP, k)[i]
            for b in nodes:
                expected = hashes.copy()
                mask = (1 << (count-1)) - 1
                if b.id > 1:
                    expected[b.id-2] = 0
                    mask ^= 1 << (b.id-2)
                b.phase(VERIFY_UP, k, mask, tuple(expected))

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
        if count > 1:
            for b in nodes[1:]:
                b.phase(ARM_DOWN, k)
            hashes = nodes[0].phase(TX_DOWN, k)
            for i, b in enumerate(nodes[1:]):
                expected = [0] * 6
                expected[i] = hashes[i]
                b.phase(VERIFY_DOWN, k, 1 << i, tuple(expected))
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


def check_increment_gains(nodes, steps):
    # Drive the real parameter reader and compare only PWM, not metadata or logs.
    def trial(session, roll=2, pitch=1, ibs=.2, indi=.7):
        profiles = []
        values = {b'roll_controller:int': roll, b'pitch_controller:int': pitch,
                  b'ibs_roll_increment_gain:float': ibs, b'indi_pitch_increment_gain:float': indi}
        for name in 'ABC':
            raw = (root / 'plants/flexible/params' / name / 'params.cfg').read_bytes()
            rows = raw.splitlines()[:-1]
            for key, value in values.items():
                index, = [i for i, row in enumerate(rows) if row.startswith(key + b'=')]
                rows[index] = key + b'=' + str(value).encode()
            body = b'\n'.join(rows) + b'\n'
            profiles.append(body + b'CRC32=%08x\n' % crc32(body))
        return [struct.unpack('<5H', row[:10]) for row in replay(nodes, session, steps, profiles)]

    baseline = trial(129)
    roll = trial(130, ibs=.1)
    pitch = trial(131, indi=.05)
    assert any(a[:2] != b[:2] for a, b in zip(baseline, roll))
    assert any(a[2] != b[2] for a, b in zip(baseline, pitch))
    assert baseline == trial(132)
    for mode in (0, 1):
        assert trial(133 + 2*mode, mode, 0) == trial(134 + 2*mode, mode, 0, .1, .35)
    print('OK SIL parameter import: IBS and INDI change PWM, both PID modes unchanged')


def check(directory, count, steps=100):
    nodes = [Board(directory, i, count) for i in range(1, count + 1)]
    for b in nodes:
        for peer in nodes:
            if b is not peer:
                b.dll.sil_can_attach(peer.id, peer.dll.sil_can_endpoint())
    first = replay(nodes, 123, steps)
    assert first == replay(nodes, 124, steps)
    if count == 3:
        check_integral_migration(nodes, steps)
        check_increment_gains(nodes, steps)
    print(f'OK SIL count={count}: 2 sessions x {steps} steps, identical PWM and no duplicate runs')


if __name__ == '__main__':
    n = aircraft_count()
    check(root / 'build/sil' / f'n{n}', n)
