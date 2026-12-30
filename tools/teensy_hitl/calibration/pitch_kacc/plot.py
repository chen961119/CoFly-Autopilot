"""Plot the complete, synchronized pitch comparison with native sampling."""

from functools import lru_cache
from pathlib import Path
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFont


INK, MUTED = '#17374a', '#516a7d'
FONTS = Path(os.environ.get('WINDIR', 'C:/Windows')) / 'Fonts'
S, WIDTH, START, STEP, H = 3, 1416, 222, 239, 161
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
    def text(self, x, y, text, size, color, bold=False, anchor='lm'):
        self.pen.text((round(x*S), round(y*S)), text, fill=color, font=face(size, bold), anchor=anchor)

    def line(self, x, y, x1, y1, color, width=1):
        self.pen.line(tuple(round(a*S) for a in (x, y, x1, y1)), fill=color, width=round(S*width))

    def save(self, path):
        size = (WIDTH * 8 // 5, round(self.height * 1.6))
        self.image.resize(size, Image.Resampling.LANCZOS).save(path)
        print(path, flush=True)
