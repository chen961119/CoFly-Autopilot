"""Plot the complete, synchronized pitch comparison with native sampling."""

import argparse
from functools import lru_cache
from pathlib import Path
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFont


CASES = {
    'indiTune': (26, 2, '两段阶跃筛选', '4 s 与 18 s 抬头至 5°，各保持 3 s 后回到 3°'),
    'roll20': (30, 3, '升速后滚转', '俯仰保持 3°，18、21、24 s 滚转 +5°、−5°、0°'),
    'pitchOnly': (18, 3, '定油门俯仰阶跃', '6 s 抬头至 5°，10 s 回到 3°，油门固定 0.30'),
    'pitchHigh': (32, 4, '升速后俯仰阶跃', '16 s 油门降至 0.35，20 s 抬头至 5°，24 s 回到 3°'),
    'challenge': (18, 3, '滚转与俯仰联合机动', '滚转 ±8°，俯仰 3° 至 6°，同步改变油门'),
    'speed20': (42, 6, '定俯仰升速与驻留', '俯仰 3°，16.40 s 油门降至 0.36，30 s 收至 0.24'),
}

COLORS = ('#0d52ad', '#d95111', '#088462')
INK, MUTED = '#17374a', '#516a7d'
FONTS = Path(os.environ.get('WINDIR', 'C:/Windows')) / 'Fonts'
S, WIDTH, START, STEP, H = 3, 1416, 222, 239, 161
CSV = {
    'tracking': (50, 't ref phi thetaRef'),
    'response': (500, 'ti theta_1 theta_2 theta_3 p_1 p_2 p_3 q_1 q_2 q_3 air opp ail ele rud'),
    'elevator': (500, 'ti de_1 de_2 de_3 us_1 us_2 us_3 speeds_1 speeds_2 speeds_3'),
}
def load(folder, duration):
    fields = {}
    for name, (rate, columns) in CSV.items():
        path = folder / (name + '.csv')
        with path.open(encoding='utf-8-sig') as f:
            if f.readline().strip().split(',') != columns.split():
                raise ValueError(f'{path}: unexpected columns')
            data = np.loadtxt(f, delimiter=',')
        if data.shape != (duration * rate, len(columns.split())) or not np.isfinite(data).all():
            raise ValueError(f'{path}: incomplete or invalid series')
        np.testing.assert_allclose(data[:, 0], np.arange(duration * rate) / rate,
                                   rtol=0, atol=1e-7, err_msg=str(path))
        fields.update(zip(columns.split(), data.T))
    np.testing.assert_allclose(fields['opp'], (fields['p_2'] - fields['p_3']) / 4, atol=1e-9, rtol=0)
    np.testing.assert_allclose(fields['air'], fields['speeds_1'], atol=1e-9, rtol=0)
    assert max(fields[f'speeds_{i}'].max() for i in range(1,4)) <= 20
    return fields


@lru_cache(None)
def face(size, bold=False):
    return ImageFont.truetype(str(FONTS / ('msyhbd.ttc' if bold else 'msyh.ttc')), size * S)


def axes(low, high):
    span = max(high - low, .01)
    order = 10. ** np.floor(np.log10(span / 4))
    unit = min((x * order for x in (1, 2, 2.5, 5, 10)),
               key=lambda step: abs(span * 1.17 / step - 4.5))
    center = (low + high) / 2
    lo = center - .585 * span
    hi = center + .585 * span
    ticks = np.arange(np.ceil(lo / unit), np.floor(hi / unit) + 1) * unit
    return lo, hi, ticks


class Chart:
    def __init__(self, case, names):
        self.duration, stride, title, conditions = CASES[case]
        self.ticks = range(0, self.duration + 1, stride)
        self.height = START + 4 * STEP + 10
        self.image = Image.new('RGB', (S * WIDTH, S * self.height), 'white')
        self.pen = ImageDraw.Draw(self.image)
        self.text(34, 35, f'{title}　/　俯仰控制对比', 29, INK, True)
        self.text(WIDTH-34, 35, f'三机柔性 SIL　·　0–{self.duration} s', 23, INK, True, 'rm')
        self.text(34, 80, conditions, 20, MUTED)
        self.text(WIDTH-34, 80, '分段滚转外环 P = 7.5    ｜    固定滚转内环', 20, INK, True, 'rm')
        self.pen.rectangle((27*S,108*S,(WIDTH-27)*S,159*S),fill='#ecf3f7')
        for i, name in enumerate(names):
            x = 67 + 340*i
            self.line(x,133,x+52,133,COLORS[i],4)
            self.text(x+67,133,name,22,COLORS[i],True)
        for dx in (0,20,40):
            self.line(1080+dx,133,1093+dx,133,INK,2)
        self.text(1147,133,'解码指令',21,INK,True)
        self.text(32,self.height-29,'俯仰 RMSE 从 1 s 起统计。指令与整机滚转角为 50 Hz，其他曲线为 500 Hz。升降舵偏角相对初始配平。',17,MUTED)
        self.text(WIDTH-33,self.height-29,'仿真时间 (s)',18,INK,True,'rm')

    def text(self, x, y, text, size, color, bold=False, anchor='lm'):
        self.pen.text((round(x*S), round(y*S)), text, fill=color, font=face(size, bold), anchor=anchor)

    def line(self, x, y, x1, y1, color, width=1):
        self.pen.line(tuple(round(a*S) for a in (x, y, x1, y1)), fill=color, width=round(S*width))

    def panel(self, row, col, runs, key, title, stat, scale):
        left = 77 + col * 468
        right = left + 363
        top = START + row * STEP
        bottom = top + H
        lo, hi, yticks = scale
        def x(t):
            return left + (right-left)*t/self.duration
        def y(v):
            return bottom - H*(v-lo)/(hi-lo)

        self.text(left-41, top-33, title, 19, INK, True)
        edge = right+6
        for color, run in reversed(list(zip(COLORS, runs))):
            values = run[key]
            if stat == 'RMSE':
                err = values[500::10]-run['thetaRef'][50:]
                s = f'{np.sqrt(np.mean(err**2)):.3f}'
            elif stat == '最小':
                s = str(int(values.min()))
            else:
                s = f'{abs(values).max():.2f}'
            self.text(edge, top-33, s, 17, color, True, 'rm')
            edge -= face(17, True).getlength(s) / S + 13
        self.text(edge, top-33, stat, 15, MUTED, False, 'rm')
        if edge-face(15).getlength(stat)/S < left-41+face(19,True).getlength(title)/S+4:
            raise ValueError('Crowded panel title: ' + title)

        for t in self.ticks:
            self.line(x(t),top,x(t),bottom,'#dbe5eb')
            self.text(x(t),bottom+19,str(t),16,MUTED,False,'mm')
        for v in yticks:
            self.line(left,y(v),right,y(v),'#99b0be' if v==0 else '#d6e3ea')
            self.text(left-9,y(v),f'{v:g}',16,MUTED,False,'rm')
        self.line(left,top,left,bottom,'#9fb7c5')
        self.line(left,bottom,right,bottom,'#9fb7c5')
        for i in reversed(range(len(runs))):
            run = runs[i]
            t = run['t' if key=='phi' else 'ti']
            samples = run[key]
            assert len(t)==len(samples) and lo<=samples.min()<=samples.max()<=hi
            px = np.rint(S*x(t)).astype(int)
            py = np.rint(S*y(samples)).astype(int)
            self.pen.line(list(zip(px.tolist(),py.tolist())),fill=COLORS[i],width=(6,7,8)[i])

        if key.startswith('theta') or key=='phi':
            cmd = runs[0]['thetaRef' if key.startswith('theta') else 'ref']
            t = runs[0]['t']
            edges = np.r_[0, np.flatnonzero(np.diff(cmd))+1, len(cmd)]
            for i,j in zip(edges[:-1],edges[1:]):
                a = x(t[i])
                b = x(t[j]) if j<len(t) else x(t[-1])
                if i:
                    self.line(a,y(cmd[i-1]),a,y(cmd[i]),INK,1.3)
                while a < b:
                    self.line(a,y(cmd[i]),min(a+7,b),y(cmd[i]),INK,1.5)
                    a += 12

    def save(self, path):
        size = (WIDTH * 8 // 5, round(self.height * 1.6))
        self.image.resize(size, Image.Resampling.LANCZOS).save(path)
        print(path, flush=True)


def draw(work, out):
    chosen=(work.parent/"selected.txt").read_text().strip()
    out.mkdir(parents=True, exist_ok=True)
    for case, (duration, *_) in CASES.items():
        profiles=['pid',chosen] if case!='indiTune' else ['pid',chosen,'g17' if chosen!='g17' else 'start']
        names=['固定 PID','选定 INDI','起始 INDI' if chosen=='g17' else '原候选 INDI']
        folders = [work/case/p for p in profiles]
        names=names[:len(profiles)]
        if not all((folder/(stem+'.csv')).is_file() for folder in folders for stem in CSV):
            print('Skipping incomplete scenario:', case, flush=True)
            continue
        runs = [load(folder,duration) for folder in folders]
        for run in runs[1:]:
            for cmd in ('ref','thetaRef'):
                np.testing.assert_allclose(run[cmd],runs[0][cmd],rtol=0,atol=1e-7)
        def bounds(*keys):
            values=[run[key] for run in runs for key in keys]
            return axes(min(v.min() for v in values),max(v.max() for v in values))
        plot = Chart(case, names)
        for row,(signal,title,stat) in enumerate([
            ('theta','俯仰角 (°)','RMSE'),('q','q (°/s)','绝对峰值'),('de','升降舵 (°)','绝对峰值')]):
            keys = [f'{signal}_{i}' for i in range(1,4)]
            scale = bounds(*(keys+['thetaRef'] if row==0 else keys))
            for col,key in enumerate(keys):
                plot.panel(row,col,runs,key,'ABC'[col]+' 机 '+title,stat,scale)
        plot.panel(3,0,runs,'air','A 机空速 (m/s)','峰值',bounds('air'))
        plot.panel(3,1,runs,'phi','整机滚转角 (°)','绝对峰值',bounds('phi','ref'))
        plot.panel(3,2,runs,'ele','三机升降舵余量 (μs)','最小',bounds('ele'))
        plot.save(out/(case+'.png'))


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('work', type=Path)
    cli.add_argument('output', type=Path)
    args = cli.parse_args()
    draw(args.work, args.output)
