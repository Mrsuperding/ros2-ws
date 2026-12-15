#!/usr/bin/env python3
"""地图质量体检：告诉你能不能拿去导航，还是得回去重扫。

判据来自实车经验，不是拍脑袋：
  - 已知区域占比太低      -> 车没走够，扫描覆盖不足
  - 占用像素比例过高      -> 位姿发散，同一面墙被画了好几层（拖影）
  - 墙线厚度 > 6 像素     -> 匹配失败在叠加，0.05m/px 下超过 0.3m 就不正常
  - 边界框尺寸远大于场地   -> 有鬼影飞出房间，典型是 odom 打滑后地图炸了

用法:
    ros2 run maturo_map map_quality ~/maps/room.pgm
"""

import json
import os
import sys

import numpy as np
import yaml


def read_pgm(path):
    with open(path, 'rb') as f:
        raw = f.read()
    if not raw.startswith(b'P5'):
        raise ValueError('只支持 P5 二进制 PGM')
    # 跳过注释行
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


def run_lengths(mask):
    """统计 mask 里连续 True 的长度分布（逐行），用来估墙厚。"""
    lengths = []
    for row in mask:
        n = 0
        for v in row:
            if v:
                n += 1
            elif n:
                lengths.append(n)
                n = 0
        if n:
            lengths.append(n)
    return np.array(lengths) if lengths else np.array([0])


def main(args=None):
    argv = sys.argv[1:]
    if not argv:
        print('用法: ros2 run maturo_map map_quality <map.pgm>')
        return 1
    pgm = os.path.expanduser(argv[0])
    if not pgm.endswith('.pgm'):
        pgm += '.pgm'
    yaml_path = pgm[:-4] + '.yaml'
    if not os.path.exists(pgm):
        print('找不到 %s' % pgm)
        return 2
    if not os.path.exists(yaml_path):
        print('找不到 %s' % yaml_path)
        return 2

    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    res = float(meta.get('resolution', 0.05))
    origin = meta.get('origin', [0.0, 0.0, 0.0])
    negate = int(meta.get('negate', 0))
    occ_th = float(meta.get('occupied_thresh', 0.65))
    free_th = float(meta.get('free_thresh', 0.196))

    img, _ = read_pgm(pgm)
    h, w = img.shape
    p = img.astype(np.float64) / 255.0
    if not negate:
        p = 1.0 - p
    free = p < free_th
    occupied = p > occ_th
    unknown = ~(free | occupied)
    known = free | occupied

    total_px = w * h
    known_px = int(known.sum())
    free_px = int(free.sum())
    occ_px = int(occupied.sum())

    known_ratio = known_px / total_px
    occ_ratio_known = occ_px / known_px if known_px else 0.0

    if occ_px:
        ys, xs = np.nonzero(occupied)
        bbox_w = (xs.max() - xs.min() + 1) * res
        bbox_h = (ys.max() - ys.min() + 1) * res
    else:
        bbox_w = bbox_h = 0.0

    # 墙厚：占用像素的横向连续长度中位数（0.05m/px 下正常 1~3 像素）
    runs = run_lengths(occupied)
    wall_thickness_px = float(np.median(runs)) if len(runs) else 0.0

    issues = []
    if known_px == 0:
        issues.append('地图是空的：没有任何空闲/占用栅格，slam_toolbox 没吃到 /scan')
    if 0 < known_ratio < 0.10:
        issues.append('已知区域只有 %.1f%%，车走的范围太小，需要继续扫' % (100 * known_ratio))
    if occ_ratio_known > 0.30:
        issues.append('占用占已知的 %.0f%%，墙被画厚了，位姿在漂（拖影）' % (100 * occ_ratio_known))
    if wall_thickness_px > 6:
        issues.append('墙线中位厚度 %.1f 像素（约 %.2fm），匹配失败在叠加'
                      % (wall_thickness_px, wall_thickness_px * res))
    if bbox_w > 60 or bbox_h > 60:
        issues.append('地图边界 %.0fx%.0f 米，明显超出场地，odom 打滑导致发散'
                      % (bbox_w, bbox_h))

    verdict = 'PASS' if not issues else 'NEEDS_WORK'

    report = {
        'pgm': os.path.abspath(pgm),
        'resolution': res,
        'size_px': [w, h],
        'size_m': [round(w * res, 2), round(h * res, 2)],
        'origin': origin,
        'known_px': known_px,
        'free_px': free_px,
        'occupied_px': occ_px,
        'known_ratio': round(known_ratio, 4),
        'occupied_ratio_in_known': round(occ_ratio_known, 4),
        'known_area_m2': round(known_px * res * res, 2),
        'wall_thickness_px': round(wall_thickness_px, 2),
        'content_bbox_m': [round(bbox_w, 2), round(bbox_h, 2)],
        'verdict': verdict,
        'issues': issues,
    }

    print('=' * 56)
    print('地图质量报告  %s' % os.path.basename(pgm))
    print('=' * 56)
    print('尺寸        %d x %d 像素  =  %.1f x %.1f 米' % (w, h, w * res, h * res))
    print('分辨率      %.3f m/px' % res)
    print('已知区域    %d px  (%.1f%%)  约 %.2f m2'
          % (known_px, 100 * known_ratio, report['known_area_m2']))
    print('  空闲      %d px' % free_px)
    print('  占用      %d px  (占已知 %.1f%%)' % (occ_px, 100 * occ_ratio_known))
    print('墙厚中位数  %.1f 像素  (约 %.2f 米)' % (wall_thickness_px, wall_thickness_px * res))
    print('内容边界    %.1f x %.1f 米' % (bbox_w, bbox_h))
    print('-' * 56)
    if issues:
        for s in issues:
            print('  [!] %s' % s)
    else:
        print('  结构和覆盖率都正常，可以直接拿去 Nav2 用')
    print('结论        %s' % verdict)
    print('=' * 56)

    out = pgm[:-4] + '.quality.json'
    with open(out, 'w') as f:
        json.dump(report, f, indent=2)
    print('明细已写入 %s' % out)
    return 0 if verdict == 'PASS' else 3


if __name__ == '__main__':
    sys.exit(main())