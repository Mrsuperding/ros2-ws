"""分析无头浏览器截图：输出布局亮度缩略图 + 指定区域的颜色分类统计。

供没有图像查看能力的环境（或快速回归）检查截图里是否出现了预期元素：
地图自由区（白/浅灰）、墙体（黑）、激光点（红）、代价地图（蓝/洋红/红）、机器人（青）、路径（绿）、天空等。

用法：
    python web/tools/analyze-shot.py web/.smoke/2d.png [left top right bottom]
默认区域为 1600x1000 窗口下的中央视口 (300, 70, 1200, 980)。
"""

import sys
from collections import Counter

from PIL import Image

RAMP = ' .:-=+*#%@'


def lum(c):
    return 0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2]


def ascii_map(img, cols=100):
    w, h = img.size
    rows = max(1, int(cols * h / w / 2.1))
    small = img.resize((cols, rows), Image.BOX)
    out = []
    for y in range(rows):
        line = ''
        for x in range(cols):
            line += RAMP[min(len(RAMP) - 1, int(lum(small.getpixel((x, y))) / 256 * len(RAMP)))]
        out.append(line)
    return out


def classify(r, g, b):
    if abs(r - 0x30) < 6 and abs(g - 0x30) < 6 and abs(b - 0x30) < 6:
        return 'bg#303030'
    if r > 225 and g > 225 and b > 225:
        return 'white(free)'
    if r < 40 and g < 40 and b < 40:
        return 'black(wall)'
    if 100 < r < 150 and 100 < g < 150 and 100 < b < 150:
        return 'gray(unknown)'
    if r > 190 and g < 110 and b < 110:
        return 'red(laser/lethal)'
    if r > 200 and g < 80 and b > 200:
        return 'magenta(inscribed)'
    if b > 200 and r < 90 and g < 120:
        return 'blue(costmap)'
    if r < 90 and g > 160 and b > 190:
        return 'cyan(robot)'
    if r < 120 and g > 170 and b < 120:
        return 'green(path/goal)'
    if b > 150 and r < 140 and g > 120:
        return 'sky-blue'
    if 140 < r < 200 and 140 < g < 200 and 140 < b < 200:
        return 'light-gray(ground)'
    return 'other'


def region_stats(img, box):
    crop = img.crop(box).convert('RGB')
    cnt = Counter(classify(*p) for p in crop.getdata())
    return cnt, crop.size[0] * crop.size[1]


def main(path, box):
    img = Image.open(path).convert('RGB')
    print('image', img.size)
    print('--- layout (luminance) ---')
    for line in ascii_map(img):
        print(line)
    cnt, total = region_stats(img, box)
    print('--- viewport region', box, 'color classes ---')
    for k, v in cnt.most_common():
        print(f'{k:22s} {v:9d} {100 * v / total:6.2f}%')


if __name__ == '__main__':
    path = sys.argv[1]
    box = tuple(int(v) for v in sys.argv[2:6]) if len(sys.argv) >= 6 else (300, 70, 1200, 980)
    main(path, box)
