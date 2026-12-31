"""Build a self-contained Classic world with absolute mesh URIs."""
from math import sin, cos
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

cad = Path(__file__).resolve().parents[1]
robot = ET.parse(cad / 'urdf/bigdog.urdf')
root = ET.Element('sdf', version='1.6')
world = ET.SubElement(root, 'world', name='default')


def add(parent, tag, value=None, **attrs):
    node = ET.SubElement(parent, tag, **attrs)
    if value is not None:
        node.text = str(value)
    return node


physics = add(world, 'physics', name='ode', type='ode')
add(physics, 'max_step_size', '0.001')
add(physics, 'real_time_update_rate', 1000)
solver = add(add(physics, 'ode'), 'solver')
add(solver, 'type', 'world')
add(add(physics.find('ode'), 'constraints'), 'cfm', 1e-6)
sun = add(world, 'light', name='sun', type='directional')
add(sun, 'direction', '-0.4 0.2 -1')
add(sun, 'diffuse', '0.9 0.9 0.9 1')
add(add(add(world, 'gui'), 'camera', name='view'), 'pose', '2 -1 1 0 0.38 2.18')
for name, xyz, size, color in [
    ('floor', '0 0 -0.05', '80 10 0.1', '0.5 0.5 0.45 1'),
    ('post', '0 -2.94 0.35', '0.2 0.2 0.7', '0 0.6 0.9 1'),
    ('step', '2 -4.32 0.055', '0.3 3 0.11', '0.1 0.4 0.2 1'),
]:
    model = add(world, 'model', name=name)
    add(model, 'static', 'true')
    add(model, 'pose', xyz + ' 0 0 0')
    link = add(model, 'link', name='base')
    for kind in ('collision', 'visual'):
        part = add(link, kind, name=kind)
        add(add(add(part, 'geometry'), 'box'), 'size', size)
    add(add(part, 'material'), 'diffuse', color)

# 沿正 X 方向铺设测试道路。固定随机种子，便于重复对比控制参数。
from random import Random
from math import atan2, hypot, radians, tan

lane_y = .6902
rng = Random(42)
gravel = add(world, 'model', name='gravel')
add(gravel, 'static', 'true')
bed = add(gravel, 'link', name='bed')


def block(link, name, pose, size, color):
    for kind in ('collision', 'visual'):
        part = add(link, kind, name=name + '_' + kind)
        add(part, 'pose', pose)
        add(add(add(part, 'geometry'), 'box'), 'size', size)
    add(add(part, 'material'), 'diffuse', color)


block(bed, 'base', f'2.45 {lane_y} 0 0 0 0', '1.5 1.6 .008', '.32 .31 .29 1')
for row in range(15):
    for col in range(16):
        x = 1.75 + .1*row + rng.uniform(-.01,.01)
        y = lane_y - .75 + .1*col + rng.uniform(-.01,.01)
        h = rng.uniform(.007,.030)
        if row == 0 and col < 2:
            h = (.007, .030)[col]
        grey = rng.uniform(.35,.68)
        block(bed, f'rock_{row}_{col}',
              f'{x} {y} {h/2} 0 0 {rng.uniform(-.6,.6)}',
              f'{rng.uniform(.055,.085)} {rng.uniform(.045,.075)} {h}',
              f'{grey} {grey*.97} {grey*.90} 1')

# 沿坡面法向下移半个厚度，使相邻路段的上表面在端点对齐。
height = 2 * tan(radians(15))
finish = 6.6 + height / tan(radians(20))
for name, start, end, low, high, color in [
    ('uphill', 3.6, 5.6, 0, height, '.64 .45 .26 1'),
    ('summit', 5.6, 6.6, height, height, '.55 .55 .52 1'),
    ('downhill', 6.6, finish, height, 0, '.34 .51 .57 1'),
]:
    section = add(world, 'model', name=name)
    add(section, 'static', 'true')
    link = add(section, 'link', name='deck')
    angle = atan2(low-high, end-start)
    cx = (start+end)/2 - .02*sin(angle)
    cz = (low+high)/2 - .02*cos(angle)
    block(link, name, f'{cx} {lane_y} {cz} 0 {angle} 0',
          f'{hypot(end-start, high-low)} 1.6 .04', color)

dog = add(world, 'model', name='Bigdog')
add(dog, 'pose', '0.8266 0.6902 0.32625 0 0 0')
poses = {'BODY': (0, 0, 0, 0)}
# 以 CAD 站姿作为关节零位，连杆向量与正运动学保持一致。
for src in robot.findall('joint'):
    parent = src.find('parent').get('link')
    child = src.find('child').get('link')
    idx = int(child[-1])
    x, y, z, pitch = poses[parent]
    dx, dy, dz = map(float, src.find('origin').get('xyz').split())
    poses[child] = (x + cos(pitch)*dx + sin(pitch)*dz, y + dy,
                    z - sin(pitch)*dx + cos(pitch)*dz, pitch)
    joint = add(dog, 'joint', name=src.get('name'), type='fixed' if idx == 4 else 'revolute')
    add(joint, 'parent', parent)
    add(joint, 'child', child)
    if idx != 4:
        axis = add(joint, 'axis')
        add(axis, 'xyz', '1 0 0' if idx == 1 else '0 -1 0')
        limit = add(axis, 'limit')
        add(limit, 'lower', -3.14)
        add(limit, 'upper', 3.14)
        add(limit, 'effort', 30)
        add(limit, 'velocity', 50)
        add(add(axis, 'dynamics'), 'damping', 0.05)

for src in robot.findall('link'):
    name = src.get('name')
    link = add(dog, 'link', name=name)
    x, y, z, pitch = poses[name]
    add(link, 'pose', f'{x} {y} {z} 0 {pitch} 0')
    inertial = add(link, 'inertial')
    add(inertial, 'pose', src.find('inertial/origin').get('xyz') + ' 0 0 0')
    add(inertial, 'mass', src.find('inertial/mass').get('value'))
    tensor = add(inertial, 'inertia')
    for key, value in src.find('inertial/inertia').attrib.items():
        add(tensor, key, value)
    mesh = cad / 'meshes' / (name + '.STL')
    assert mesh.is_file()
    visual = add(link, 'visual', name='visual')
    add(add(add(visual, 'geometry'), 'mesh'), 'uri', "model://meshes/" + mesh.name)
    collision = add(link, 'collision', name='collision')
    geom = add(collision, 'geometry')
    if name == 'BODY':
        add(add(geom, 'box'), 'size', '0.25 0.16 0.11')
        continue
    side = 1 if name[1] == 'L' else -1
    if name.endswith('1'):
        front = 1 if name[0] == 'F' else -1
        add(collision, 'pose', f'{front*.065} {-side*.01} 0 -1.570796 0 0')
        cylinder = add(geom, 'cylinder')
        add(cylinder, 'radius', .05)
        add(cylinder, 'length', .03)
    elif name.endswith('2'):
        add(collision, 'pose', f'-0.07 {side*.08} -0.06 0 -0.9163 0')
        add(add(geom, 'box'), 'size', '0.15 0.02 0.02')
    elif name.endswith('3'):
        add(collision, 'pose', f'0.05 {side*.02} -0.06 0 0.7854 0')
        add(add(geom, 'box'), 'size', '0.12 0.02 0.02')
    else:
        add(add(geom, 'sphere'), 'radius', .03)

add(dog, 'plugin', name='vmc', filename='libbigdog.so')
ET.indent(root)
ET.ElementTree(root).write(sys.argv[1], encoding='utf-8')
