"""Plot complete three-board SIL traces with only B_loop_pitch changed.

python plot_pitch_b.py WORK OUTPUTDIR
WORK contains SCENARIO/pid{7,9}_b{01,1}/{tracking,response,elevator}.csv.
Requires NumPy, Pillow, and Microsoft YaHei. Missing scenarios are skipped.
"""
import argparse
from functools import lru_cache
from pathlib import Path
import os

import numpy as np
from PIL import Image, ImageChops, ImageDraw, ImageFont


CASES = {
    'speed20': (42, 6, '20 m/s 内升速与驻留', '滚转 0°，俯仰 3°，16.96 s 减油，30 s 收油'),
    'speed': (42, 6, '阶梯升速与收油', '滚转 0°，俯仰 3°，阶梯给油，30 s 开始收油'),
    'challenge': (18, 2, '大指令机动', '滚转 ±8°，俯仰 3° 至 6°，同步改变油门'),
    'train': (12, 2, '常规阶跃', '滚转 ±5°，俯仰 3° 至 5°，油门固定 0.30'),
    'extended': (26, 2, '联合机动', '滚转 ±5°，17 s 增加俯仰指令和油门，21 s 恢复'),
}
LABELS = {
    'air': 'A 机空速 (m/s)',
    'phi': '整机滚转角 (°)',
    'theta': 'A 机俯仰角 (°)',
    'p': 'B 机滚转角速度 p (°/s)',
    'q': 'A 机俯仰角速度 q (°/s)',
    'de': 'A 机升降舵相对配平角 (°)',
    'ail': '三机副翼 PWM 最小余量 (μs)',
    'ele': '三机升降舵 PWM 最小余量 (μs)',
}
CSV = {
    'tracking': (50, 't ref phi thetaRef'),
    'response': (500, 'ti theta_1 theta_2 theta_3 p_1 p_2 p_3 q_1 q_2 q_3 air opp ail ele rud'),
    'elevator': (500, 'ti de_1 de_2 de_3 us_1 us_2 us_3 speeds_1 speeds_2 speeds_3'),
}
PROFILES = ('pid7_b01', 'pid7_b1', 'pid9_b01', 'pid9_b1')
FONTS = Path(os.environ.get('WINDIR', 'C:/Windows')) / 'Fonts'
INK, MUTED, BLUE, ORANGE, BOTH = '#12354a', '#476375', '#156097', '#cf471b', '#6d3990'
S, WIDTH, START, STEP, H = 3, 1420, 201, 203, 133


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
    return {key: fields[source] for key, source in (
        ('t', 't'), ('ti', 'ti'), ('rollCmd', 'ref'), ('pitchCmd', 'thetaRef'),
        ('air', 'air'), ('phi', 'phi'), ('theta', 'theta_1'), ('q', 'q_1'),
        ('p', 'p_2'), ('de', 'de_1'), ('ail', 'ail'), ('ele', 'ele'))}


@lru_cache(None)
def face(size, bold=False):
    return ImageFont.truetype(str(FONTS / ('msyhbd.ttc' if bold else 'msyh.ttc')), size * S)


def axes(low, high):
    span = max(high - low, .01)
    order = 10. ** np.floor(np.log10(span / 4))
    unit = min((x * order for x in (1, 2, 2.5, 5, 10)),
               key=lambda step: abs(span * 1.17 / step - 4.5))
    lo = low - .085 * span
    hi = high + .085 * span
    ticks = np.arange(np.ceil(lo / unit), np.floor(hi / unit) + 1) * unit
    return lo, hi, ticks


def fmt(value):
    return f'{value:.2f}'.rstrip('0').rstrip('.')


class Chart:
    def __init__(self, case, count):
        self.duration, stride, title, conditions = CASES[case]
        self.ticks = range(0, self.duration + 1, stride)
        self.height = START + count * STEP + 25
        self.image = Image.new('RGB', (S * WIDTH, S * self.height), 'white')
        self.pen = ImageDraw.Draw(self.image)
        self.text(32, 34, f'{title}　/　俯仰角速度目标滤波对照', 29, INK, True)
        self.text(WIDTH - 36, 34, f'三机 SIL　·　0–{self.duration} s', 23, INK, True, 'rm')
        self.text(34, 77, conditions + '　｜　舵面纯延迟 10 ms，500 Hz 更新', 18, MUTED)
        for x, name, col in [(838, 'B_loop_pitch = 0.1', BLUE), (1065, 'B_loop_pitch = 1', ORANGE),
                             (1280, '共同指令', INK)]:
            if col == INK:
                for dx in (0, 20):
                    self.line(x + dx, 77, x + dx + 13, 77, col, 2)
            else:
                self.line(x, 77, x + 33, 77, col, 4)
            self.text(x + 42, 77, name, 17, col, True)
        for col, pid in enumerate((7, 9)):
            x = 26 + col * 702
            self.pen.rectangle((x*S, 104*S, (x+665)*S, 146*S), fill='#e9f1f5')
            self.text(x + 16, 124, f'分段 PID{pid}', 22, INK, True)
            self.text(x + 649, 124, '两组响应共用纵轴', 17, MUTED, False, 'rm')
        self.text(33, self.height-25, '同列仅改 B_loop_pitch。左右列量程可能不同。PWM 余量为 0 表示指令触限。', 17, MUTED)
        self.line(815, self.height-25, 849, self.height-25, BOTH, 4)
        self.text(861, self.height-25, '紫色表示两条线在图中重叠', 17, BOTH, True)
        self.text(WIDTH-33, self.height-25, '仿真时间 (s)', 18, INK, True, 'rm')

    def text(self, x, y, text, size, color, bold=False, anchor='lm'):
        self.pen.text((round(x*S), round(y*S)), text, fill=color, font=face(size, bold), anchor=anchor)

    def line(self, x, y, x1, y1, color, width=1):
        self.pen.line(tuple(round(a*S) for a in (x, y, x1, y1)), fill=color, width=round(S*width))

    def panel(self, col, row, key, pair, scale):
        left = 99 + col * 702
        right = left + 578
        top = START + row * STEP
        bottom = top + H
        lo, hi, ticks = scale
        def x(t):
            return left + (right-left) * t / self.duration
        def y(v):
            return bottom - H * (v-lo)/(hi-lo)

        self.text(left-2, top-27, LABELS[key], 19, INK, True)
        if key in ('ail', 'ele'):
            info = [f'{np.sum(run[key] <= 0)} 拍' for run in pair]
            label = '触限'
        else:
            info = [fmt(np.max(np.abs(run[key]))) for run in pair]
            label = '最大绝对值'
        right_edge = right
        for value, color in reversed(list(zip(info, (BLUE, ORANGE)))):
            self.text(right_edge, top-27, value, 18, color, True, 'rm')
            right_edge -= face(18, True).getlength(value)/S + 19
        self.text(right_edge, top-27, label, 16, MUTED, False, 'rm')
        if right_edge - face(16).getlength(label)/S < left + face(19, True).getlength(LABELS[key])/S + 3:
            raise ValueError('Panel labels overlap')
        for t in self.ticks:
            self.line(x(t), top, x(t), bottom, '#dfe9ee')
            self.text(x(t), bottom+18, str(t), 16, MUTED, False, 'mm')
        for val in ticks:
            self.line(left, y(val), right, y(val), '#9dafbc' if val == 0 else '#d4e2e9')
            self.text(left-11, y(val), '0' if val == 0 else f'{val:g}', 16, MUTED, False, 'rm')
        self.line(left, top, left, bottom, '#a4b9c4')
        self.line(left, bottom, right, bottom, '#a4b9c4')
        # Mark shared pixels in a third colour so a coincident response remains visible.
        bounds = (S*left, S*top, S*right+1, S*bottom+1)
        layers = []
        for run, color in zip(pair, (BLUE, ORANGE)):
            t = run['t' if key == 'phi' else 'ti']
            samples = run[key]
            assert len(t) == len(samples) and lo <= samples.min() <= samples.max() <= hi
            # Draw every point at its logged timestamp, retaining the native sampling rate.
            px = np.rint((x(t)-left)*S).astype(int)
            py = np.rint((y(samples)-top)*S).astype(int)
            layer = Image.new('L', ((right-left)*S+1, H*S+1), 0)
            ImageDraw.Draw(layer).line(list(zip(px.tolist(), py.tolist())), fill=255, width=6)
            self.image.paste(color, bounds, layer)
            layers.append(layer)
        self.image.paste(BOTH, bounds, ImageChops.multiply(*layers))
        if key in ('theta', 'phi'):
            ref = pair[0]['rollCmd' if key == 'phi' else 'pitchCmd']
            ts = pair[0]['t']
            edges = np.r_[0, np.flatnonzero(np.diff(ref)) + 1, len(ref)]
            for i, j in zip(edges[:-1], edges[1:]):
                a = x(ts[i])
                b = x(ts[j]) if j < len(ts) else x(ts[-1])
                if i:
                    self.line(a, y(ref[i-1]), a, y(ref[i]), INK, 1.4)
                while a < b:
                    self.line(a, y(ref[i]), min(b, a+9), y(ref[i]), INK, 1.5)
                    a += 15

    def save(self, path):
        size = (WIDTH * 8 // 5, round(self.height * 1.6))
        self.image.resize(size, Image.Resampling.LANCZOS).save(path)
        print(path, flush=True)


def draw(work, out):
    out.mkdir(parents=True, exist_ok=True)
    for case, (duration, *_) in CASES.items():
        folders = [work/case/p for p in PROFILES]
        if not all((folder/(stem+'.csv')).is_file() for folder in folders for stem in CSV):
            print('Skipping incomplete scenario:', case, flush=True)
            continue
        runs = [load(folder, duration) for folder in folders]
        for run in runs[1:]:
            for cmd in ('rollCmd', 'pitchCmd'):
                np.testing.assert_allclose(run[cmd], runs[0][cmd], atol=1e-7, rtol=0)
        keys = ['air' if case in ('speed', 'speed20') else 'phi', 'theta', 'p', 'q', 'de', 'ail', 'ele']
        plot = Chart(case, len(keys))
        pairs = [runs[:2], runs[2:]]
        for row, key in enumerate(keys):
            limits = []
            for pair in pairs:
                values = [run[key] for run in pair]
                if key in ('phi', 'theta'):
                    values.append(pair[0]['rollCmd' if key == 'phi' else 'pitchCmd'])
                limits.append((min(v.min() for v in values), max(v.max() for v in values)))
            shared = min(a for a, b in limits), max(b for a, b in limits)
            if shared[1]-shared[0] < 1.8*min(b-a for a, b in limits):
                limits = [shared, shared]
            for col, pair in enumerate(pairs):
                plot.panel(col, row, key, pair, axes(*limits[col]))
        plot.save(out/(case+'.png'))


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('work', type=Path)
    cli.add_argument('output', type=Path)
    args = cli.parse_args()
    draw(args.work, args.output)
