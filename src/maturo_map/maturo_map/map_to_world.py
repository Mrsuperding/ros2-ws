#!/usr/bin/env python3
"""把建好的占据栅格地图（pgm+yaml）反向生成 Gazebo 仿真世界（SDF）。

用途：实车扫出来的 room.pgm，转成仿真世界后，Nav2 可以先在仿真里
用同一份地图预演导航，验证通过再上实车。物理世界 <-> 仿真世界切换的
第一步：地图是同一份，导航参数是同一份，只有数据源不同。

做法（贪心矩形分解，纯 numpy，不依赖 OpenCV）：
  1. 读 pgm，按 yaml 阈值得到占用掩码
  2. 把占用像素贪心分解成若干矩形（墙段），过小的碎片按噪声丢弃
  3. 每个矩形 -> 一个 SDF box 墙体，坐标按 yaml origin 换算成世界系
  4. 输出 world.sdf：ground_plane + sun + 墙体集合

坐标换算（与 map_server 一致）：
  像素 (col, row) -> 世界 (x, y)：
      x = origin_x + (col + 0.5) * res
      y = origin_y + (h - row - 0.5) * res      # pgm 第 0 行在上方

用法:
    ros2 run maturo_map map_to_world ~/maps/room.pgm
    # 可选参数:
    ros2 run maturo_map map_to_world ~/maps/room.pgm \
        --wall-height 1.0 --min-wall 0.15 -o ~/maps/room.world
"""

import argparse
import os
import sys

import numpy as np
import yaml


def read_pgm(path):
    """复用 map_quality 的 P5 读取逻辑，保持行为一致。"""
    with open(path, 'rb') as f:
        raw = f.read()
    if not raw.startswith(b'P5'):
        raise ValueError('只支持 P5 二进制 PGM')
    idx = 2
    fields = []
    while len(fields) < 3:
        while idx < len(raw) and raw[idx:idx + 1].isspace():
            idx += 1
        if raw[idx:idx + 1] == b'#':
            while raw[idx:idx + 1] not in (b'\n', b''):
                idx += 1
            continue
        start = idx
        while idx < len(raw) and not raw[idx:idx + 1].isspace():
            idx += 1
        fields.append(int(raw[start:idx]))
    idx += 1
    w, h, maxval = fields
    data = np.frombuffer(raw[idx:idx + w * h], dtype=np.uint8).reshape(h, w)
    return data, maxval


def load_occupied_mask(pgm_path, yaml_path):
    """读 pgm+yaml，返回 (占用掩码, 分辨率, origin)。"""
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    res = float(meta.get('resolution', 0.05))
    origin = [float(v) for v in meta.get('origin', [0.0, 0.0, 0.0])]
    negate = int(meta.get('negate', 0))
    occ_th = float(meta.get('occupied_thresh', 0.65))

    img, _ = read_pgm(pgm_path)
    p = img.astype(np.float64) / 255.0
    if not negate:
        p = 1.0 - p
    occupied = p > occ_th
    return occupied, res, origin


def decompose_rects(mask):
    """贪心矩形分解：反复取最上最左的占用像素，向右取满宽，再向下取满高。

    返回 [(row0, col0, rows, cols), ...]。水平墙会得到宽矩形，
    竖直墙会得到窄长矩形（宽=墙厚），都能正确表达。
    """
    m = mask.copy()
    rects = []
    rows, cols = m.shape
    while True:
        occ = np.nonzero(m)
        if len(occ[0]) == 0:
            break
        r0, c0 = int(occ[0][0]), int(occ[1][0])
        # 向右扩展：同行连续占用
        c1 = c0
        while c1 < cols and m[r0, c1]:
            c1 += 1
        width = c1 - c0
        # 向下扩展：整行段保持占用
        r1 = r0 + 1
        while r1 < rows and m[r1, c0:c1].all():
            r1 += 1
        height = r1 - r0
        rects.append((r0, c0, height, width))
        m[r0:r1, c0:c1] = False
    return rects


def rects_to_walls(rects, res, origin, h_px, min_wall_m):
    """矩形 -> 世界系墙段列表 [(cx, cy, sx, sy)]，过滤短碎片。"""
    ox, oy = origin[0], origin[1]
    walls = []
    for r0, c0, nrows, ncols in rects:
        sx = ncols * res
        sy = nrows * res
        # 碎片过滤：两个方向都小于 min_wall 的当噪声丢掉
        if sx < min_wall_m and sy < min_wall_m:
            continue
        # 像素中心 -> 世界坐标（pgm 行向下增长，y 向上）
        cx = ox + (c0 + ncols / 2.0) * res
        cy = oy + (h_px - r0 - nrows / 2.0) * res
        walls.append((cx, cy, sx, sy))
    return walls


def sdf_box(name, cx, cy, sx, sy, height):
    return (
        '    <model name="%s">\n'
        '      <pose>%.4f %.4f %.4f 0 0 0</pose>\n'
        '      <static>true</static>\n'
        '      <link name="link">\n'
        '        <collision name="collision">\n'
        '          <geometry><box><size>%.4f %.4f %.4f</size></box></geometry>\n'
        '        </collision>\n'
        '        <visual name="visual">\n'
        '          <geometry><box><size>%.4f %.4f %.4f</size></box></geometry>\n'
        '          <material>\n'
        '            <ambient>0.4 0.4 0.4 1</ambient>\n'
        '            <diffuse>0.6 0.6 0.6 1</diffuse>\n'
        '          </material>\n'
        '        </visual>\n'
        '      </link>\n'
        '    </model>\n'
        % (name, cx, cy, height / 2.0, sx, sy, height, sx, sy, height))


def build_sdf(walls, wall_height):
    parts = [
        '<?xml version="1.0" ?>\n',
        '<sdf version="1.6">\n',
        '  <world name="maturo_map_world">\n',
        '    <include><uri>model://ground_plane</uri></include>\n',
        '    <include><uri>model://sun</uri></include>\n',
        '    <physics name="default_physics" type="ode">\n',
        '      <max_step_size>0.01</max_step_size>\n',
        '      <real_time_update_rate>100</real_time_update_rate>\n',
        '      <real_time_factor>1.0</real_time_factor>\n',
        '    </physics>\n',
    ]
    for i, (cx, cy, sx, sy) in enumerate(walls):
        parts.append(sdf_box('wall_%03d' % i, cx, cy, sx, sy, wall_height))
    parts.append('  </world>\n</sdf>\n')
    return ''.join(parts)


def main(args=None):
    argv = sys.argv[1:]
    ap = argparse.ArgumentParser(
        prog='map_to_world', description='pgm+yaml -> Gazebo SDF world')
    ap.add_argument('pgm', help='占据栅格地图，如 ~/maps/room.pgm')
    ap.add_argument('-o', '--output', default=None,
                    help='输出 world 文件，默认与 pgm 同目录同名 .world')
    ap.add_argument('--wall-height', type=float, default=1.0,
                    help='墙体高度（米），默认 1.0')
    ap.add_argument('--min-wall', type=float, default=0.15,
                    help='最小墙段长度（米），小于此的碎片按噪声丢弃，默认 0.15')
    ns = ap.parse_args(argv)

    pgm = os.path.expanduser(ns.pgm)
    if not pgm.endswith('.pgm'):
        pgm += '.pgm'
    yaml_path = pgm[:-4] + '.yaml'
    if not os.path.exists(pgm):
        print('找不到 %s' % pgm)
        return 2
    if not os.path.exists(yaml_path):
        print('找不到 %s' % yaml_path)
        return 2
    out = os.path.expanduser(ns.output) if ns.output else pgm[:-4] + '.world'

    occupied, res, origin = load_occupied_mask(pgm, yaml_path)
    h_px = occupied.shape[0]
    rects = decompose_rects(occupied)
    walls = rects_to_walls(rects, res, origin, h_px, ns.min_wall)
    if not walls:
        print('占用像素分解后没有有效墙段，地图可能是空的')
        return 3

    sdf = build_sdf(walls, ns.wall_height)
    with open(out, 'w') as f:
        f.write(sdf)

    xs = [w[0] for w in walls]
    ys = [w[1] for w in walls]
    print('=' * 56)
    print('地图 -> Gazebo 世界转换完成')
    print('=' * 56)
    print('输入        %s (%dx%d px, %.3f m/px)'
          % (os.path.basename(pgm), occupied.shape[1], h_px, res))
    print('占用矩形    %d 个 -> 墙段 %d 个 (过滤 <%.2fm 碎片)'
          % (len(rects), len(walls), ns.min_wall))
    print('墙体高度    %.2f m' % ns.wall_height)
    print('墙段范围    x [%.2f, %.2f]  y [%.2f, %.2f] m'
          % (min(xs), max(xs), min(ys), max(ys)))
    print('输出        %s' % out)
    print('=' * 56)
    print('下一步: gzserver %s 后 spawn 差速小车即可复用 Nav2 链路' % out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
