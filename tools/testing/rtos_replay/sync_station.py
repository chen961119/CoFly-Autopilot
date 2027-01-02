"""Exercise the actual Tk parameter table and both command encodings, no serial port."""
from pathlib import Path
import sys
import tempfile
import tkinter as tk
import zlib
from types import SimpleNamespace
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'ground_station'))
from main import GroundStation
from protocol import Parameter, validate_edit
from parameter_view import display_group
from parameter_file import decode_sd_file, encode_sd_file
import simulation
from x6_link import RadioLink
import x6_protocol as x6


def check(root, folder):
    station = GroundStation(root, settings_path=folder / 'settings.json')
    station.auto_paused = True
    station.auto_probe = False
    station.show_page('参数')
    station.parameters = {
        'flight_mode': Parameter('flight_mode', 0, 0, 1, 'Control', 'Mode', 'int'),
        'Kp_pitch_angle': Parameter('Kp_pitch_angle', 5., 0, 10, 'Attitude', 'P'),
        'aircraft_id': Parameter('aircraft_id', 2, 0, 3, 'Aircraft', 'ID', 'int', 'EEPROM')}
    station._render_table()
    station.connected = True
    station.caps = {'param_sync': '2', 'stream': '1'}
    sent = []
    station.worker = SimpleNamespace(send=sent.append)
    station.sync_due = float('inf')
    root.update_idletasks()
    tree = station.tree
    assert list(tree['columns'])[1:3] == ['name', 'sync']
    assert tree.column('sync', 'width') < 70
    names = zlib.crc32(b'flight_mode\0Kp_pitch_angle\0aircraft_id\0')

    def reply(mask, value=None, limit=32, storage="SAVED"):
        fields = ['allowed=3', f'checked={mask}', f'names={names}',
                  f'limit={limit}', f'storage={storage}']
        if value is not None:
            fields.extend(['name=flight_mode', f'value={value}'])
        station._handle_reply((station.gcs_pending['id'], 'SYNC', fields))

    station._request('SYNC', automatic=True)
    reply(0)
    assert tree.set('aircraft_id', 'sync') == ''
    groups = station.group_list
    rows = {groups.set(i, 'label'): i for i in groups.get_children()}
    assert list(rows) == ['总览', 'Control', 'PID控制', 'Aircraft']
    assert groups.selection() == (rows['总览'],) and groups.set(rows['总览'], 'count') == '3'

    def choose(label):
        groups.selection_set(rows[label])
        root.update()

    choose('PID控制')
    assert tree.get_children() == ('Kp_pitch_angle',)
    assert 'group' not in tree['displaycolumns'] and tree.set('Kp_pitch_angle', 'sync') == '☐'
    station.filter_text.set('pitch')
    station._render_table()
    assert station.active_group == 'PID控制' and station.filter_text.get() == 'pitch'
    station.filter_text.set('flight')
    assert not tree.get_children()
    choose('Control')
    assert not station.filter_text.get() and tree.get_children() == ('flight_mode',)
    assert len(station.parameters) == 3
    x,y,w,h = tree.bbox('flight_mode', 'value')
    station._edit_cell(SimpleNamespace(x=x+w//2, y=y+h//2))
    assert station.editing_name == 'flight_mode'
    choose('总览')
    assert station.editing_name is None and len(tree.get_children()) == 3
    assert 'group' in tree['displaycolumns']
    assert not any(cmd.startswith((b'PARAM SET ', b'GCS SYNC ')) for cmd in sent[1:])
    station._sort_heading('name')
    station.filter_text.set('flight')
    root.update_idletasks()
    assert tree.set('flight_mode', 'sync') == '☐'
    def cell(column):
        x, y, w, h = tree.bbox('flight_mode', column)
        return SimpleNamespace(x=x+w//2, y=y+h//2)
    station._sync_click(cell('sync'))
    assert sent[-1].endswith(b' flight_mode 1\n')
    assert tree.set('flight_mode', 'sync') == '☐'  # no speculative check
    reply(1, 0, storage="PENDING")
    assert tree.set('flight_mode', 'sync') == '☑' and '本机待写卡' in station.sync_status.get()
    assert '1/32' in station.sync_status.get()
    station._sort_heading('sync')
    station._edit_cell(cell('value'))
    assert station.editing_name == 'flight_mode'
    station.new_value.set('1')
    station.write_parameter()
    assert sent[-1].startswith(b'PARAM SET ') and sent[-1].endswith(b' flight_mode 1\n')
    station._handle_reply((station.pending['id'], 'OK', ['flight_mode','int','1','PENDING']))
    station._request('SYNC', automatic=True)
    reply(1)
    assert '本机无待保存项' in station.sync_status.get()
    assert station.sync_due == float('inf')
    # Use a one-slot fixture to exercise both paths without adding 31 dummy rows.
    station._request('SYNC', automatic=True)
    reply(1, limit=1)
    station.filter_text.set('Kp_pitch')
    root.update_idletasks()
    x,y,w,h = tree.bbox('Kp_pitch_angle','sync')
    station._sync_click(SimpleNamespace(x=x+w//2,y=y+h//2))
    assert not station.gcs_pending and '最多同步' in station.status.get()
    station.filter_text.set('flight')
    root.update_idletasks()
    station._sync_click(cell('sync'))
    assert sent[-1].endswith(b' flight_mode 0\n')
    reply(0)
    assert tree.set('flight_mode', 'sync') == '☐'
    # Type a new value and click the checkbox without Enter. A failed write
    # cannot broadcast the previous value, and a successful SET must precede SYNC.
    station._edit_cell(cell('value'))
    station.new_value.set('0')
    station._sync_click(cell('sync'))
    assert sent[-1].startswith(b'PARAM SET ') and not station.gcs_pending
    before = len(sent)
    station._handle_reply((station.pending['id'], 'ERROR', ['RANGE', 'Rejected']))
    assert len(sent) == before and not station.gcs_pending
    station._edit_cell(cell('value'))
    station.new_value.set('0')
    station._sync_click(cell('sync'))
    assert sent[-1].endswith(b' flight_mode 0\n') and not station.gcs_pending
    station._handle_reply((station.pending['id'], 'OK', ['flight_mode','int','0','PENDING']))
    assert sent[-1].startswith(b'GCS SYNC ') and sent[-1].endswith(b' flight_mode 1\n')
    reply(1, 0)
    root.update_idletasks()
    station._sync_click(cell('sync'))
    reply(0)
    station._edit_cell(cell('value'))
    station.new_value.set('1')
    station.write_parameter()
    station._sync_click(cell('sync'))
    assert not station.gcs_pending and station.pending['check_after']
    station._handle_reply((station.pending['id'], 'OK', ['flight_mode','int','1','PENDING']))
    assert sent[-1].startswith(b'GCS SYNC ')
    reply(1, 1, storage="RAM_ONLY")
    assert '本机仅内存' in station.sync_status.get()
    # Simulate a board value changing while the table was open.
    station._request('SYNC', 'flight_mode', '1')
    reply(1, 0)
    assert station.parameters['flight_mode'].value == 0 and tree.set('flight_mode','value') == '0'
    station.show_page('通讯连接')
    root.update_idletasks()
    caps = ['version=1', 'imu=BMI088_SPI', 'airspeed=MS4525', 'rotate=MT6701',
            'radio=SBUS','calibration=SUPPORTED','flight_modes=REMOVED','param_sync=2']
    digest = '0123456789abcdef' * 2 + '01234567'
    for reported in (digest, None, 'bad', 'unknown', digest):
        station._request('CAPS')
        station._handle_reply((station.gcs_pending['id'], 'CAPS',
                               caps + ([f'git_commit={reported}'] if reported else [])))
        assert station.version_entry.get() == (digest if reported == digest else '固件未提供版本号')
    station.device_label.set('A')
    assert station.version_entry.get() == digest and station.version_entry.instate(['readonly'])
    station._reset_transactions()
    assert station.version_entry.get() == '等待识别'
    radio = RadioLink(sent.append, folder, query_tuning=False)
    radio.select('binary')
    radio.send(b'GCS SYNC 91 flight_mode 1\n')
    assert sent[-1] == x6.pack(x6.COMMANDS['GCS SYNC'], 91, b'\x0bflight_mode\x011')
    assert x6.COMMANDS['GCS SYNC'] == 42
    station.worker = None
    for name, raw, label in (
            ('roll_pid_lpf_fc', 'Control', 'PID控制'), ('configurationAngle', 'Configuration', 'PID控制'),
            ('airspeed_control_enabled', 'Airspeed', 'Control'), ('pitch_des_local_rate_lpf_fc', 'Control', '增量式控制'),
            ('indi_pitch_q_gain', 'INDI', '增量式控制'), ('ibs_roll_eff', 'IBS', '增量式控制'),
            ('ibs_roll_segment_length_m', 'IBS', '增量式控制'),
            ('sd_param_save_enabled', 'Storage', 'Aircraft'), ('mt6701_zero', 'Sensors', 'Sensor'),
            ('imu_calibration_valid', 'IMU Calibration', 'Sensor')):
        assert display_group(Parameter(name, 0, 0, 1, raw, 'test')) == label
    key = 'RC5_TUNE_LOW'
    station.filter_text.set('')
    station.parameters = {key: Parameter(key, 0, -10, 10, 'RC tuning', 'CH5 low', read_only=True)}
    station._render_table()
    station._apply_sync(dict(names=zlib.crc32(key.encode()+b'\0'), allowed='1', checked='1', limit=32,
                             storage='SAVED', name=key, value='3.5'), True)
    assert tree.set(key, 'group') == 'Radio' and tree.set(key, 'sync') == '☑' and tree.set(key, 'value') == '3.5'
    try:
        validate_edit(station.parameters[key], '4')
        raise AssertionError('RC_MAP must stay read-only for PARAM SET')
    except ValueError:
        pass
    # An old snapshot can carry per-position coefficients and earlier model keys.
    old = {'aircraft_id': Parameter('aircraft_id', 1, 0, 3, 'Aircraft', 'ID', 'int', 'EEPROM')}
    for i, letter in enumerate('abc'):
        key = 'ibs_roll_eff_' + letter
        old[key] = Parameter(key, -210.-i, -1000, -.001, 'IBS', 'eff')
    for key, value in (('ibs_roll_max_accel', 2.5), ('ibs_roll_max_jerk', 47)):
        old[key] = Parameter(key, value, 0, 1000, 'IBS', 'model')
    snapshot = encode_sd_file(old)
    station.parameters = {
        'ibs_roll_eff': Parameter('ibs_roll_eff', -233., -1000, -.001, 'IBS', 'eff'),
        'roll_pid_rate_limit_dps': Parameter('roll_pid_rate_limit_dps', 1., 0, 1000, 'Attitude', 'test'),
        'pitch_pid_rate_limit_dps': Parameter('pitch_pid_rate_limit_dps', 1., 0, 1000, 'Attitude', 'test'),
        'indi_pitch_angle_gain': Parameter('indi_pitch_angle_gain', 1., 0, 1000, 'INDI', 'test'),
        'indi_pitch_ff_limit_dps': Parameter('indi_pitch_ff_limit_dps', 1., 0, 1000, 'INDI', 'test'),
        'indi_pitch_q_limit_dps': Parameter('indi_pitch_q_limit_dps', 1., 0, 1000, 'INDI', 'test'),
        'ibs_roll_k1': Parameter('ibs_roll_k1', 1., 0, 1000, 'IBS', 'test'),
        'ibs_roll_k2': Parameter('ibs_roll_k2', 1., 0, 1000, 'IBS', 'test'),
        'ibs_roll_angle_jerk': Parameter('ibs_roll_angle_jerk', 1., 0, 1000, 'IBS', 'test'),
        'ibs_roll_angle_h_s': Parameter('ibs_roll_angle_h_s', 1., 0, 1000, 'IBS', 'test'),
        'ibs_roll_rate_jerk': Parameter('ibs_roll_rate_jerk', 1., 0, 1000, 'IBS', 'test'),
        'ibs_roll_rate_h_s': Parameter('ibs_roll_rate_h_s', 1., 0, 1000, 'IBS', 'test'),
    }
    for i in (1, 2, 3):
        station.parameters['aircraft_id'] = Parameter('aircraft_id', i, 0, 3, 'Aircraft', 'ID', 'int', 'EEPROM')
        restored = decode_sd_file(snapshot, station.parameters)
        assert restored['ibs_roll_eff'] == -209.-i
        assert restored['ibs_roll_angle_jerk'] == 2.5 and restored['ibs_roll_rate_jerk'] == 47
        assert restored['ibs_roll_k2'] == 24 and restored['indi_pitch_angle_gain'] == 5
        assert restored['roll_pid_rate_limit_dps'] == restored['pitch_pid_rate_limit_dps'] == 240
        data = bytearray(simulation.SIZE)
        index = simulation.TABLE + (i-1)*simulation.LIMIT
        data[index:index+len(snapshot)] = snapshot
        data[256+(i-1)*256+3] = 1
        definitions = ''.join(f'{p.name}\t{p.dtype}\t{p.minimum}\t{p.maximum}\t{p.group}\t{p.description}\n'
                              for p in station.parameters.values())
        data[simulation.META:] = (definitions + 'sd_param_save_enabled\tint\t0\t1\tStorage\tSave\n').encode()
        rows = simulation.parameters(data, i-1)
        assert all(abs(float(rows[k][2])-v) < 1e-6 and rows[k][-1] == 'EDITABLE'
                   for k, v in restored.items())
    station._render_table()
    for name in restored:
        expected = 'PID控制' if '_pid_' in name else '增量式控制'
        assert tree.set(name, 'group') == expected and tree.set(name, 'description') != 'test'
    station.filter_text.set('jerk')
    station._render_table()
    assert set(tree.get_children()) == {'ibs_roll_angle_jerk', 'ibs_roll_rate_jerk'}
    station.filter_text.set('预测步长')
    station._render_table()
    assert set(tree.get_children()) == {'ibs_roll_rate_h_s', 'ibs_roll_angle_h_s'}
    print('OK Tk group selection, filters, local checkboxes, edit-before-check, failed SET, SD status, Git version and X6')


if __name__ == '__main__':
    with tempfile.TemporaryDirectory() as tmp:
        root = tk.Tk()
        root.attributes('-alpha', 0)
        try:
            check(root, Path(tmp))
        finally:
            root.destroy()
