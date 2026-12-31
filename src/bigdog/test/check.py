import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from urllib.parse import unquote, urlparse

world = ET.parse(sys.argv[1]).find('world')
assert float(world.findtext('physics/max_step_size')) == .001
dog = world.find("model[@name='Bigdog']")
assert len(dog.findall('link')) == 17
assert len(dog.findall("joint[@type='revolute']")) == 12
assert len(dog.findall("joint[@type='fixed']")) == 4
for link in dog.findall('link'):
    uri = link.findtext('visual/geometry/mesh/uri')
    assert Path(__file__).resolve().parents[1].joinpath("meshes",Path(uri).name).is_file()
    assert float(link.findtext('inertial/mass')) > 0
    assert link.find('collision/geometry') is not None
height = float(dog.findtext('pose').split()[2])
for leg in ('FR', 'FL', 'BR', 'BL'):
    parent = 'BODY'
    for i in range(1, 5):
        name = f'{leg}_{i}'
        joint = dog.find(f"joint[@name='{name}A']")
        assert joint.findtext('parent') == parent and joint.findtext('child') == name
        if i < 4:
            assert joint.findtext('axis/xyz') == ('1 0 0' if i == 1 else '0 -1 0')
        parent = name
    foot = dog.find(f"link[@name='{leg}_4']")
    bottom = height + float(foot.findtext('pose').split()[2]) - float(
        foot.findtext('collision/geometry/sphere/radius'))
    assert 0 < bottom < .01

from math import sin, cos, isclose, sqrt, tan, radians
h = 2*(2-sqrt(3))
for name, a, b, za, zb in [('uphill',3.6,5.6,0,h),('summit',5.6,6.6,h,h),('downhill',6.6,6.6+h/tan(radians(20)),h,0)]:
    c = world.find(f"model[@name='{name}']/link/collision")
    x,y,z,_,pitch,_ = map(float,c.findtext('pose').split())
    length,width,t = map(float,c.findtext('geometry/box/size').split())
    for d,xx,zz in [(-length/2,a,za),(length/2,b,zb)]:
        assert isclose(x+d*cos(pitch)+t/2*sin(pitch),xx,abs_tol=1e-8)
        assert isclose(z-d*sin(pitch)+t/2*cos(pitch),zz,abs_tol=1e-8)
assert len(world.findall("model[@name='gravel']/link/collision")) == 241

rocks = world.findall("model[@name='gravel']/link/collision")[1:]
tops = [float(c.findtext('pose').split()[2]) + float(c.findtext('geometry/box/size').split()[2])/2 for c in rocks]
assert len(tops)==240 and min(tops)==.007 and max(tops)==.030
