# Local test for map_to_world.py: build a synthetic pgm+yaml (6x5 m room
# with two furniture boxes, same geometry as sim_world.py), run the
# converter, and verify wall segments reconstruct the room bounds.

import os
import subprocess
import sys
import tempfile

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(HERE, 'src', 'maturo_map', 'maturo_map', 'map_to_world.py')

RES = 0.05
W, H = 120, 100          # 6.0 x 5.0 m
OX, OY = -3.0, -2.5      # origin so room spans [-3,3]x[-2.5,2.5]


def build_pgm():
    # occupancy grid: 0=free(white), 255=occupied(black)
    img = np.full((H, W), 255, dtype=np.uint8)
    # walls: 2px thick border
    img[:2, :] = 0
    img[-2:, :] = 0
    img[:, :2] = 0
    img[:, -2:] = 0
    # furniture boxes (occupied)
    img[40:56, 20:36] = 0    # box A
    img[60:84, 100:112] = 0  # box B
    return img


def main():
    tmp = tempfile.mkdtemp(prefix='m2w_test_')
    pgm = os.path.join(tmp, 'room.pgm')
    yml = os.path.join(tmp, 'room.yaml')
    out = os.path.join(tmp, 'room.world')

    img = build_pgm()
    with open(pgm, 'wb') as f:
        f.write(b'P5\n%d %d\n255\n' % (W, H))
        f.write(img.tobytes())
    with open(yml, 'w') as f:
        yaml.safe_dump({
            'image': 'room.pgm', 'resolution': RES,
            'origin': [OX, OY, 0.0], 'negate': 0,
            'occupied_thresh': 0.65, 'free_thresh': 0.196,
        }, f)

    r = subprocess.run([sys.executable, SCRIPT, pgm, '-o', out],
                       capture_output=True, text=True, encoding='utf-8')
    print(r.stdout)
    if r.returncode != 0:
        print('STDERR:', r.stderr)
        print('FAIL: converter returned %d' % r.returncode)
        return 1

    content = open(out).read()
    assert '<sdf version="1.6">' in content, 'missing sdf header'
    assert 'model://ground_plane' in content, 'missing ground_plane'
    assert 'model://sun' in content, 'missing sun'
    n_models = content.count('<model name="wall_')
    print('wall models:', n_models)
    assert n_models >= 4, 'expected at least 4 wall segments (border)'

    # verify geometry: parse poses and sizes (collision box only, visual repeats it)
    import re
    poses = re.findall(r'<pose>([-\d.]+) ([-\d.]+) ([-\d.]+) 0 0 0</pose>', content)
    sizes = re.findall(
        r'<collision name="collision">\s*<geometry><box><size>([-\d.]+) ([-\d.]+) ([-\d.]+)</size>',
        content)
    assert len(poses) == len(sizes) == n_models, \
        'poses=%d sizes=%d models=%d' % (len(poses), len(sizes), n_models)

    # room border walls: expect segments covering x in [-3,3], y in [-2.5,2.5]
    xs = [float(p[0]) for p in poses]
    ys = [float(p[1]) for p in poses]
    # horizontal walls (top/bottom): width ~6m
    horiz = [(float(s[0]), float(s[1])) for p, s in zip(poses, sizes)
             if float(s[0]) > float(s[1])]
    long_h = [s for s in horiz if s[0] > 5.0]
    assert len(long_h) >= 2, 'expected >=2 long horizontal walls, got %s' % long_h
    # vertical walls: height ~5m
    vert = [(float(s[0]), float(s[1])) for p, s in zip(poses, sizes)
             if float(s[1]) > float(s[0])]
    long_v = [s for s in vert if s[1] > 4.0]
    assert len(long_v) >= 2, 'expected >=2 long vertical walls, got %s' % long_v

    # wall y positions should be near +-2.5 (top/bottom border, 2px=0.1m thick)
    wall_ys = sorted(set(round(float(p[1]), 2) for p in poses
                         if abs(float(p[1])) > 2.0))
    print('border wall y positions:', wall_ys)
    assert any(abs(y - 2.45) < 0.1 for y in wall_ys), wall_ys
    assert any(abs(y + 2.45) < 0.1 for y in wall_ys), wall_ys

    print('PASS: room bounds reconstructed, %d wall segments' % n_models)
    return 0


if __name__ == '__main__':
    sys.exit(main())
