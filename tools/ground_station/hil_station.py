"""HITL is a USB view on the existing station, independent of the UDP simulator."""
import json
import re
import time
from datetime import datetime
from pathlib import Path
import tkinter as tk
from tkinter import ttk

from main import GroundStation
from station_protocol import decode_fields

RUNS = Path(__file__).resolve().parents[1] / 'teensy_hitl' / 'runs' / 'station'
STAGES = ('空闲','等待静默','拍间就绪','已准备','上行接收','上行验证','上行发送',
          '主机计算','下行接收','下行验证','下行发送','从机计算','故障')


class HilGroundStation(GroundStation):
    hitl = True

    def __init__(self, root, folder=RUNS):
        self.identity = {}
        self.fragments = bytearray()
        self.config_until = 0
        self.progress = None
        self.progress_at = 0
        self.frames = None
        run = folder / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        run.mkdir(parents=True)
        super().__init__(root, settings_path=folder/'settings.json')
        self.auto_connect.set(False)
        self.log_file = (run/'usb_rx.log').open('ab')
        self.frames = (run/'frames.jsonl').open('w', encoding='utf8')
        self.record_button.configure(text='停止原始记录')
        root.title('CoFly · 三机 HITL 配置与监视 · USB')
        self.hil_status = tk.StringVar(root, value='等待 HITL 身份确认 · 物理输出禁用')
        ttk.Label(self.pages['飞行'], textvariable=self.hil_status, wraplength=1050).pack(fill='x')
        self.info_button = ttk.Button(self.pages['通讯连接'], text='查询 HITL 身份和会话', command=self.query_info)
        self.info_button.pack(anchor='w', padx=12)
        self._update_controls()

    def _auto_connect_tick(self, now):
        # Only the manually selected USB connection may be used.
        self.auto_connect.set(False)

    def query_info(self):
        if self.connected and self.worker:
            self.worker.send(b'HIL INFO\n')

    @property
    def configurable(self):
        return (self.connected and self.caps.get('hil') == '1'
                and self.caps.get('parameter_config') == 'SUPPORTED'
                and (self.caps.get('hil_usb') == '1' or time.monotonic() < self.config_until))

    def _update_controls(self):
        super()._update_controls()
        if not hasattr(self,'parameter_read'):
            return
        for b in (self.reboot_button, self.radio_calibrate_button,
                  self.sd_download_button, self.parameter_reset_sd, *self.action_buttons):
            b.configure(state='disabled')
        if not self.configurable:
            for b in (self.parameter_read,self.parameter_load_file,self.parameter_save_file,self.read_button):
                b.configure(state='disabled')
            self._cancel_edit()
        if self.connected:
            self.link_label.set('USB · HITL ' + ('可配置' if self.configurable else
                                '只读' if self.caps.get('hil')=='1' else '未识别'))

    def _terminal_payload(self, kind, payload):
        if kind=='rx':
            self.fragments.extend(payload)
            while b'\n' in self.fragments:
                line, _, self.fragments = self.fragments.partition(b'\n')
                if not line.startswith(b'[CoFly HIL] '):
                    continue
                fields = dict(re.findall(rb'(\w+)=(\d+)',line))
                keys = ('id','count','ready','session','next','stage')
                self.identity = {k:int(fields[k.encode()]) for k in keys
                                 if k.encode() in fields and len(fields[k.encode()])<=10}
                if self.identity.get('stage')!=0 or self.identity.get('count') not in (1,3,4,5,7):
                    self.config_until=0
                self.status.set('HITL 身份 · '+str(self.identity))
                self._update_controls()
            if len(self.fragments)>4096:
                self.fragments.clear()
        return super()._terminal_payload(kind,payload)

    def _start_request(self,*args):
        if self.configurable and args and args[0] in ('READ','SET'):
            return super()._start_request(*args)
        self.status.set('需要板端确认配置窗口已开启')
        self.file_import=None

    def _edit_cell(self,event):
        if self.configurable:
            super()._edit_cell(event)

    def _request(self,verb,*args,automatic=False):
        if (verb in ('CAPS','DATA','CONFIG') or (verb == 'TIMES' and self._streaming())) and not args:
            return super()._request(verb,automatic=automatic)

    def send_command(self):
        words=self.command.get().split()
        if words==['HIL','INFO']:
            self.query_info()
        elif len(words)==3 and words[0]=='GCS' and words[1] in ('CAPS','DATA','CONFIG') and words[2].isdigit():
            self._request(words[1])
        else:
            self.send_help()

    def send_help(self):
        self.status.set('终端只允许 HIL INFO、GCS CAPS / DATA / CONFIG id')

    def _handle_reply(self,reply):
        request,kind,fields=reply
        if self.frames:
            self.frames.write(json.dumps([time.time(),*reply],ensure_ascii=False)+'\n')
            self.frames.flush()
        if kind not in ('CAPS','DATA','CONFIG'):
            if kind=='ERROR':
                self.config_until=0
            return super()._handle_reply(reply)
        stream = request == 0 and self._streaming() and kind in ('DATA','CONFIG')
        if not stream and (not self.gcs_pending or (request,kind)!=(self.gcs_pending['id'],self.gcs_pending['verb'])):
            return
        self.config_until=0
        try:
            meta=decode_fields(kind,fields)
            stage=int(meta.get('hil_stage',self.identity.get('stage',-1)))
            node=int(meta.get('hil_node',meta.get('aircraft_id',self.identity.get('id',0))))
            count=int(meta.get('hil_count',meta.get('count',self.identity.get('count',0))))
            if (meta.get('hil')!='1' or count not in (1,3,4,5,7) or node not in range(count+1)
                    or meta.get('hil_physical_output_enabled','0')!='0'):
                raise ValueError('设备身份或输出状态不符合 HITL')
        except (ValueError,KeyError) as error:
            self.disconnect()
            self.status.set(str(error))
            return
        if (stage==0 and meta.get('hil_configurable')=='1' and meta.get('read_only')=='0'
                and meta.get('hil_valid')!='1'):
            self.config_until=time.monotonic()+2
        if kind=='CAPS':
            self.query_info()
        if kind=='CONFIG' and (meta.get('aircraft_id',node)!=node or meta.get('count')!=count):
            self.disconnect()
            self.status.set('HITL 机号不匹配')
            return
        key=(meta.get('hil_session'),meta.get('hil_step'))
        if meta.get('hil_valid')=='1' and self.progress!=key:
            self.progress=key
            self.progress_at=time.monotonic()
        super()._handle_reply(reply)
        if meta.get('hil_valid')!='1':
            self.data.clear()
            self.configuration.clear()
            self._render_data()
        label=STAGES[stage] if 0<=stage<len(STAGES) else '阶段未知'
        self.hil_status.set(f"机号 {node} / {count} · 就绪 {meta.get('hil_ready',self.identity.get('ready','?'))} · "
                            f"{label} · 会话 {key[0]} · 拍 {key[1] if meta.get('hil_valid')=='1' else '—'} · "
                            f"虚拟许可 {meta.get('hil_virtual_permit','?')} · SD 行 {meta.get('hil_sd_rows','—')} "
                            f"丢弃 {meta.get('hil_sd_dropped','—')} 错误 {meta.get('hil_sd_errors','—')}")
        if meta.get('hil_reboot_required')=='1':
            self.status.set('等待持久化成功后手动重启，重启前不能开始会话')
        self._update_controls()

    def _render_data(self):
        super()._render_data()
        for k,v in self.metric_vars.items():
            if (k.startswith('rc') and self.data.get('hil_raw_rc_valid')!='1') or k in ('ax','ay','az','angle'):
                v.set('未注入')
            if k in ('gx','gy','gz') and k in self.data:
                v.set(f'{self.data[k]:.2f}')
            if k=='locked':
                v.set('物理输出禁用')
        if self.data.get('hil_raw_rc_valid')!='1':
            for bar in self.rc_bars:
                bar['value']=0
        if self.data.get('hil_normalized_rc_valid')!='1':
            for v in self.rc_normalized:
                v.set('未注入')

    def _draw_horizon(self,name=None):
        super()._draw_horizon(name)
        for card in self.attitude_cards.values():
            if card['state'].get()=='本机 IMU':
                card['state'].set('本机 HITL 注入')

    def _station_tick(self):
        super()._station_tick()
        if self.connected and self.caps and not self._streaming() and not self.gcs_pending and not self.pending:
            self._request('DATA',automatic=True)
        if not self.data or time.monotonic()-self.progress_at>2:
            self.freshness.set('暂无新提交的 HITL 样本')
        if not self.configurable:
            self._update_controls()

    def disconnect(self):
        self.config_until=0
        self.fragments.clear()
        self.identity.clear()
        self.progress=None
        self.progress_at=0
        super().disconnect()
        if hasattr(self,'hil_status'):
            self.hil_status.set('已断开')

    def close(self):
        if self.frames:
            self.frames.close()
        super().close()
