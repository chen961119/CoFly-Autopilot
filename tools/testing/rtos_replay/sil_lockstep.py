"""Replay the lockstep protocol against the compiled SIL nodes, without sockets."""
from binascii import crc_hqx, crc32
import ctypes as ct
from math import radians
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


def replay(nodes, session, steps, profiles=None, pitch_stick=1350):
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
            state = struct.pack('<15fI', b.id, 2, 3, k * .1, .1, .2, 14, 1600, pitch_stick, 1700, 1550,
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


def check_control_parameters(nodes, steps):
    # Drive the real parameter reader and compare only PWM, not metadata or logs.
    def trial(session, roll=2, pitch=1, ibs=.2, indi=.7, delay=10, tau=15,
              legacy=False, pitch_stick=1350, ref=15, old_ibs=False, old_slopes=False,
              legacy_eff=False, peer_eff=None, legacy_model=False, **overrides):
        profiles = []
        values = {b'roll_controller:int': roll, b'pitch_controller:int': pitch,
                  b'ibs_roll_increment_gain:float': ibs, b'indi_pitch_increment_gain:float': indi,
                  b'indi_pitch_servo_delay_ms:float': delay, b'indi_pitch_servo_tau_ms:float': tau,
                  b'indi_pitch_eff_ref_mps:float': ref}
        values.update({(key + ':float').encode(): value for key,value in overrides.items()})
        for name in 'ABC':
            raw = (root / 'plants/flexible/params' / name / 'params.cfg').read_bytes()
            rows = raw.splitlines()[:-1]
            if old_ibs:
                rows = [r for r in rows if not r.startswith(b'ibs_roll_') or r.startswith(b'ibs_roll_increment_gain:')]
                rows[1] = b'COUNT=%d' % (len(rows) - 2)
            if peer_eff is not None and name != 'A':
                values[b'ibs_roll_eff:float'] = peer_eff
            if old_slopes:
                rows.extend([b'indi_pitch_pwm_to_rad_k:float=0.003', b'ibs_roll_pwm_to_rad_k:float=0.002'])
                rows[1] = b'COUNT=%d' % (len(rows) - 2)
            for key, value in values.items():
                index, = [i for i, row in enumerate(rows) if row.startswith(key + b'=')]
                if value is None:
                    del rows[index]
                    rows[1] = b'COUNT=%d' % (len(rows) - 2)
                    continue
                if legacy and key.endswith(b'_ms:float'):
                    key, value = key.replace(b'_ms:', b'_s:'), value / 1000
                if legacy and key.endswith((b'_up_deg:float', b'_down_deg:float')):
                    key, value = key.replace(b'_deg:', b'_rad:'), radians(value)
                rows[index] = key + b'=' + str(value).encode()
            if legacy_model:
                rows = [r.replace(b'ibs_roll_angle_jerk:', b'ibs_roll_max_accel:')
                         .replace(b'ibs_roll_rate_jerk:', b'ibs_roll_max_jerk:') for r in rows]
            if legacy_eff:
                idx, = [i for i,r in enumerate(rows) if r.startswith(b'ibs_roll_eff:float=')]
                local = rows[idx].split(b'=')[1]
                rows[idx:idx+1] = [b'ibs_roll_eff_' + letter.lower().encode() + b':float=' +
                                   (local if name == letter else b'-99') for letter in 'ABC']
                rows[1] = b'COUNT=%d' % (len(rows) - 2)
            body = b'\n'.join(rows) + b'\n'
            profiles.append(body + b'CRC32=%08x\n' % crc32(body))
        # The large pitch step stays rate-limited and hides changes to the servo model.
        trace = replay(nodes, session, steps, profiles, pitch_stick=pitch_stick)
        return [struct.unpack('<5H', row[:10]) for row in trace]

    baseline = trial(129)
    roll = trial(130, ibs=.1)
    pitch = trial(131, indi=.05)
    assert any(a[:2] != b[:2] for a, b in zip(baseline, roll))
    assert any(a[2] != b[2] for a, b in zip(baseline, pitch))
    assert baseline == trial(132)
    for mode in (0, 1):
        assert trial(133 + 2*mode, mode, 0) == trial(134 + 2*mode, mode, 0, .1, .35)
    print('OK SIL parameter import: IBS and INDI change PWM, both PID modes unchanged')
    model = dict(ibs_roll_k1=8, ibs_roll_k2=6, ibs_roll_angle_jerk=1, ibs_roll_angle_h_s=.4,
                 ibs_roll_rate_jerk=15, ibs_roll_rate_h_s=.08)
    indi_outer = dict(indi_pitch_angle_gain=1, indi_pitch_q_limit_dps=3, indi_pitch_ff_limit_dps=2)
    limits = dict(roll_pid_rate_limit_dps=3, pitch_pid_rate_limit_dps=2)
    missing = dict.fromkeys(model | indi_outer | limits)
    assert baseline == trial(185, legacy_eff=True, **missing)
    jerk = dict(ibs_roll_angle_jerk=2.5, ibs_roll_rate_jerk=47)
    assert baseline != trial(203, **jerk) == trial(204, legacy_model=True, **jerk)
    assert baseline == trial(186, **limits)
    for i, (key, value) in enumerate(model.items()):
        changed = trial(187+i, **{key: value})
        assert any(a[:2] != b[:2] for a, b in zip(baseline, changed)), key
    for mode in (0, 1):
        pid = trial(193+mode, mode, 0)
        assert pid == trial(195+mode, mode, 0, **model, **indi_outer)
        assert pid == trial(197+mode, mode, 0, **missing)
        limited = trial(199+mode, mode, 0, **limits)
        assert any(a[:2] != b[:2] for a, b in zip(pid, limited))
        assert any(a[2] != b[2] for a, b in zip(pid, limited))
    print('OK SIL model gains, prediction times, PID limits, mode separation and legacy defaults')
    assert baseline == trial(137, legacy=True)
    small_step = trial(138, pitch_stick=1524)
    for i, key in enumerate(('indi_pitch_angle_gain', 'indi_pitch_q_limit_dps')):
        changed = trial(201+i, pitch_stick=1524, **{key: indi_outer[key]})
        assert any(a[2] != b[2] for a, b in zip(small_step, changed)), key
    for i, settings in enumerate((dict(delay=30), dict(tau=40))):
        changed = trial(139 + 2*i, pitch_stick=1524, **settings)
        assert changed == trial(140 + 2*i, pitch_stick=1524, legacy=True, **settings)
        assert any(a[2] != b[2] for a, b in zip(small_step, changed))
    print('OK SIL servo model: both settings affect elevator PWM, seconds and ms give identical PWM')
    for i, ref in enumerate((10, 17.5, 20)):
        changed = trial(143 + i, pitch_stick=1524, ref=ref)
        for board in range(3):
            assert any(a[2] != b[2] for a, b in zip(small_step[board::3], changed[board::3]))
    assert small_step == trial(146, pitch_stick=1524, ref=None)
    assert small_step == trial(147, pitch_stick=1524, ref=None, legacy=True)
    assert trial(148, pitch=0, ref=10) == trial(149, pitch=0, ref=20)
    print('OK SIL reference airspeed: all three INDI elevators respond, legacy = 15 m/s, PID unchanged')

    # Compare with pitch PID at fixed airspeed so only IBS responds.
    fixed = trial(150, pitch=0)
    assert fixed == trial(151, pitch=0, old_ibs=True)
    # At half spacing, the same roll error requests half the acceleration difference.
    short = trial(166, pitch=0, ibs_roll_segment_length_m=.75)
    assert short != fixed and short == trial(167, pitch=0, ibs=.1)
    for session, length in ((173, .1), (174, 10)):
        assert trial(session, pitch=0, ibs_roll_segment_length_m=length) != fixed
    assert fixed == trial(168, pitch=0, ibs_roll_segment_length_m=None)
    for mode in (0, 1):
        assert trial(169+2*mode, mode, 0) == trial(170+2*mode, mode, 0, ibs_roll_segment_length_m=.75)
    print('OK SIL IBS spacing: legacy = 1.5 m, half spacing = half gain, both PID modes unchanged')
    for i, settings in enumerate((dict(ibs_roll_eff_ref_mps=11), dict(ibs_roll_eff=-170),
                                  dict(airspeed_min=17), dict(airspeed_max=12),
                                  dict(ibs_roll_servo_delay_ms=25), dict(ibs_roll_servo_tau_ms=30),
                                  dict(ibs_roll_up_deg=9), dict(ibs_roll_down_deg=19))):
        changed = trial(152+i, pitch=0, **settings)
        assert any(a[:2] != b[:2] for a, b in zip(fixed, changed)), settings
    assert fixed == trial(181, pitch=0, peer_eff=-120)
    assert fixed == trial(182, pitch=0, legacy_eff=True)
    assert trial(183, pitch=0, ibs_roll_eff=-170) == trial(184, pitch=0, ibs_roll_eff=-170, legacy_eff=True)
    print('OK SIL IBS: local effectiveness only, peer independence and legacy profiles')
    travel = dict(indi_pitch_up_deg=17.5, indi_pitch_down_deg=22.5,
                  ibs_roll_up_deg=10.5, ibs_roll_down_deg=26.5)
    measured = trial(164, **travel)
    assert measured == trial(165, legacy=True, **travel)
    assert any(a[:2] != b[:2] for a, b in zip(baseline, measured))
    assert any(a[2] != b[2] for a, b in zip(baseline, measured))
    print('OK SIL INDI and IBS: asymmetric degree travel matches legacy radians')
    assert baseline == trial(161, old_slopes=True)
    print('OK SIL INDI and IBS: retired PWM slopes in old profiles ignored')
    assert trial(162, roll=1, pitch=0) == trial(163, roll=1, pitch=0, ibs_roll_eff_ref_mps=12)
    print('OK SIL IBS: live airspeed with throttle PI off, shared clamp, actuator, legacy and PID')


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
        check_control_parameters(nodes, steps)
    print(f'OK SIL count={count}: 2 sessions x {steps} steps, identical PWM and no duplicate runs')


if __name__ == '__main__':
    n = aircraft_count()
    check(root / 'build/sil' / f'n{n}', n)
