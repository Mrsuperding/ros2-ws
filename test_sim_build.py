# Local test for sim_build.py: feed an occupancy grid the way the web front-end
# sends it (int8 values as base64), build the map files + Gazebo world, then
# reload them from disk and verify the room bounds are reconstructed.
#
#   python test_sim_build.py

import base64
import os
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, 'src', 'maturo_map'))

from maturo_map.sim_build import grid_from_json, grid_from_pgm, build_world  # noqa: E402

RES = 0.05
W, H = 140, 120          # 7.0 x 6.0 m
OX, OY = -3.5, -3.0      # room walls at |x| = 3.0, |y| = 2.5 (2 px thick)


def build_grid():
    """nav_msgs/OccupancyGrid 语义：-1 未知 / 0 空闲 / 100 占据（与 map_server 一致，行 0 为 y 最大处）"""
    data = np.full((H, W), -1, dtype=np.int8)
    for r in range(H):
        y = OY + (H - r - 0.5) * RES
        for c in range(W):
            x = OX + (c + 0.5) * RES
            if abs(x) <= 3.0 and abs(y) <= 2.5:
                data[r, c] = 0
    # 四面墙：2 px 厚
    wall_x0 = int(((-3.0) - OX) / RES)
    wall_y0 = int(((-2.5) - OY) / RES)
    data[:, wall_x0:wall_x0 + 2] = np.where(data[:, wall_x0:wall_x0 + 2] == 0, 100, data[:, wall_x0:wall_x0 + 2])
    data[:, W - wall_x0 - 2:W - wall_x0] = np.where(data[:, W - wall_x0 - 2:W - wall_x0] == 0, 100, data[:, W - wall_x0 - 2:W - wall_x0])
    data[H - wall_y0 - 2:H - wall_y0, :] = np.where(data[H - wall_y0 - 2:H - wall_y0, :] == 0, 100, data[H - wall_y0 - 2:H - wall_y0, :])
    data[wall_y0:wall_y0 + 2, :] = np.where(data[wall_y0:wall_y0 + 2, :] == 0, 100, data[wall_y0:wall_y0 + 2, :])
    # 一件家具：1 m x 0.8 m at (1.0, 0.5)
    bx0, bx1 = int((0.5 - OX) / RES), int((1.5 - OX) / RES)
    by0, by1 = int((0.1 - OY) / RES), int((0.9 - OY) / RES)
    data[H - by1:H - by0, bx0:bx1] = 100
    return data


def main():
    data = build_grid()
    payload = {
        'width': W, 'height': H, 'resolution': RES, 'origin': [OX, OY],
        'data_b64': base64.b64encode(data.astype(np.int8).tobytes()).decode(),
    }
    occupied, unknown, res, origin, h_px = grid_from_json(payload)
    assert occupied.shape == (H, W) and unknown.shape == (H, W)
    assert occupied.sum() > 0 and (~unknown).sum() > 0
    print('grid ok: occupied=%d unknown=%d' % (occupied.sum(), unknown.sum()))

    tmp = tempfile.mkdtemp(prefix='simbuild_test_')
    out_base = os.path.join(tmp, 'web_sim')
    result = build_world(occupied, unknown, res, origin, out_base, wall_height=1.0, min_wall=0.15)
    assert result['ok'], result
    for key in ('world', 'map_yaml', 'map_pgm'):
        assert os.path.exists(result[key]), '%s missing' % key
    print('build ok: walls=%d bounds=%s' % (result['walls'], [round(v, 2) for v in result['bounds']]))

    xmin, xmax, ymin, ymax = result['bounds']
    assert xmin <= -3.0 and xmax >= 3.0, 'room x bounds not reconstructed: %s' % result['bounds']
    assert ymin <= -2.5 and ymax >= 2.5, 'room y bounds not reconstructed: %s' % result['bounds']

    # 世界文件必须是合法 SDF，包含墙体 model 和 ground_plane
    with open(result['world'], encoding='utf-8') as f:
        sdf = f.read()
    assert '<sdf version="1.6">' in sdf and 'model://ground_plane' in sdf
    assert sdf.count('<model name="wall_') == result['walls']

    # 反向：用生成的 pgm + yaml 再建一次，墙体数量应一致
    occupied2, _, res2, origin2, _ = grid_from_pgm(result['map_pgm'])
    assert abs(res2 - RES) < 1e-9 and abs(origin2[0] - OX) < 1e-6 and abs(origin2[1] - OY) < 1e-6
    result2 = build_world(occupied2, None, res2, origin2, os.path.join(tmp, 'web_sim_2'))
    assert result2['walls'] == result['walls'], 'reload mismatch: %d vs %d' % (result2['walls'], result['walls'])
    print('reload ok: walls=%d' % result2['walls'])

    # 坏输入应给出清晰错误
    try:
        grid_from_json({'width': 3, 'height': 2, 'resolution': 0.05, 'origin': [0, 0], 'data_b64': base64.b64encode(b'123').decode()})
        raise AssertionError('length mismatch not detected')
    except ValueError as e:
        print('bad input ok: %s' % e)
    print('PASS')


if __name__ == '__main__':
    main()
