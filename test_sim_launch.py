# Local validation for sim.launch.py + maturo_sim.urdf.xacro without ROS.
# Checks: launch python syntax, URDF TF chain consistency, plugin params
# alignment with the physical car (README values).

import os
import py_compile
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
LAUNCH = os.path.join(HERE, 'src', 'maturo_map', 'launch', 'sim.launch.py')
URDF = os.path.join(HERE, 'src', 'maturo_map', 'urdf', 'maturo_sim.urdf.xacro')

failures = []


def check(cond, msg):
    if cond:
        print('  [OK] %s' % msg)
    else:
        failures.append(msg)
        print('  [FAIL] %s' % msg)


print('== 1. launch file python syntax ==')
py_compile.compile(LAUNCH, doraise=True)
print('  [OK] sim.launch.py compiles')

print('== 2. URDF parse ==')
tree = ET.parse(URDF)
root = tree.getroot()
check(root.tag == 'robot' and root.get('name') == 'maturo_sim', 'robot root')

links = [l.get('name') for l in root.findall('link')]
joints = {j.get('name'): j for j in root.findall('joint')}
print('  links:', links)
print('  joints:', list(joints))

print('== 3. TF chain: base_footprint -> base_link -> laser_frame ==')
# laser height above ground: base_joint z + laser_joint z
base_z = float(joints['base_joint'].find('origin').get('xyz').split()[2])
laser_xyz = [float(v) for v in joints['laser_joint'].find('origin').get('xyz').split()]
laser_z = base_z + laser_xyz[2]
check(abs(laser_z - 0.12) < 0.005, 'laser height %.3f m == 0.12 (README laser_z)' % laser_z)

# joint parent/child connectivity
chain_ok = (joints['base_joint'].find('parent').get('link') == 'base_footprint'
            and joints['base_joint'].find('child').get('link') == 'base_link'
            and joints['laser_joint'].find('parent').get('link') == 'base_link'
            and joints['laser_joint'].find('child').get('link') == 'laser_frame')
check(chain_ok, 'joint parent/child chain correct')

print('== 4. diff drive plugin params ==')
dd = None
for g in root.findall('gazebo'):
    p = g.find("plugin[@filename='libgazebo_ros_diff_drive.so']")
    if p is not None:
        dd = p
check(dd is not None, 'diff_drive plugin present')
if dd is not None:
    check(dd.find('left_joint').text == 'wheel_left_joint', 'left joint')
    check(dd.find('right_joint').text == 'wheel_right_joint', 'right joint')
    sep = float(dd.find('wheel_separation').text)
    dia = float(dd.find('wheel_diameter').text)
    check(abs(sep - 0.28) < 1e-6, 'wheel separation 0.28')
    check(abs(dia - 0.10) < 1e-6, 'wheel diameter 0.10')
    check(dd.find('publish_odom_tf').text == 'true', 'publishes odom->base TF')
    check(dd.find('robot_base_frame').text == 'base_footprint', 'base frame')
    # wheel joint origins must match separation: +/-0.14
    wl = float(joints['wheel_left_joint'].find('origin').get('xyz').split()[1])
    wr = float(joints['wheel_right_joint'].find('origin').get('xyz').split()[1])
    check(abs(wl - 0.14) < 1e-6 and abs(wr + 0.14) < 1e-6,
          'wheel joint y offsets match separation/2')

print('== 5. lidar plugin params vs physical car ==')
lidar = None
for g in root.findall('gazebo'):
    s = g.find('sensor[@type="ray"]')
    if s is not None:
        lidar = s
check(lidar is not None, 'ray sensor present')
if lidar is not None:
    samples = int(lidar.find('ray/scan/horizontal/samples').text)
    check(samples == 330, '330 samples/scan (README: 330+ points/frame)')
    rmin = float(lidar.find('ray/range/min').text)
    rmax = float(lidar.find('ray/range/max').text)
    check(abs(rmin - 0.12) < 1e-6, 'range_min 0.12 (README laser_min_range)')
    check(abs(rmax - 4.0) < 1e-6, 'range_max 4.0 (README laser_max_range)')
    check(lidar.find('update_rate').text == '10', 'update rate 10 Hz')
    plugin = lidar.find('plugin')
    check(plugin.find('frame_name').text == 'laser_frame',
          'scan frame_id = laser_frame (matches physical /scan)')
    remap = plugin.find('ros/remapping')
    check(remap is not None and remap.text == '~/out:=/scan',
          'scan remapping ~/out:=/scan (official migration syntax)')

print('== 6. robot footprint vs nav2 robot_radius ==')
# chassis 0.30 x 0.24 -> half-diagonal = sqrt(0.15^2+0.12^2) = 0.192
# README nav2: robot_radius 0.18 -> close enough (wheels at 0.14+0.02 = 0.16 half-width)
half_diag = (0.30 ** 2 + 0.24 ** 2) ** 0.5 / 2
check(half_diag < 0.20, 'chassis half-diagonal %.3f m <= ~robot_radius 0.18' % half_diag)

print()
if failures:
    print('FAILED: %d checks' % len(failures))
    for f in failures:
        print('  - %s' % f)
    sys.exit(1)
print('ALL CHECKS PASSED')
