#!/usr/bin/env python3
"""WLR-01 URDF self-check (pure Python, no ROS needed).
Usage: check_model.py [path/to/wlr01_isaac.urdf | expanded wlr01.urdf]
Checks: one kinematic tree; every link has a valid inertial (positive mass, positive-definite tensor, triangle
inequality); mesh files exist; at the nominal stance the wheels touch z = 0 when base_link is at 0.157 m; total mass
and centre of gravity match the CAD budget; nominal stance inside the joint limits; IMU and camera axes point the
documented way. Exit code 1 on any failure."""
import math, os, sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, '..', 'urdf', 'wlr01_isaac.urdf')
EXPECT_MASS, EXPECT_COG = 1.5564, (-0.0057, -0.0001, 0.1149)     # CAD budget (model_report.md), ground frame
NOMINAL = {'left_hip_joint': 0.8278, 'left_knee_joint': 1.6556, 'right_hip_joint': 0.8278, 'right_knee_joint': 1.6556}
fails = []
def check(ok, msg):
    print(('  ok   ' if ok else '  FAIL ') + msg)
    if not ok: fails.append(msg)

def vec(s, n=3): return [float(x) for x in (s or ' '.join(['0']*n)).split()]
def rpy_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr], [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr], [-sp, cp*sr, cp*cr]]
def axis_R(a, q):
    n = math.sqrt(sum(x*x for x in a)); x, y, z = (v/n for v in a); c, s, C = math.cos(q), math.sin(q), 1 - math.cos(q)
    return [[c + x*x*C, x*y*C - z*s, x*z*C + y*s], [y*x*C + z*s, c + y*y*C, y*z*C - x*s], [z*x*C - y*s, z*y*C + x*s, c + z*z*C]]
def mm(A, B): return [[sum(A[i][k]*B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
def mv(A, v): return [sum(A[i][k]*v[k] for k in range(3)) for i in range(3)]
def add(a, b): return [a[i] + b[i] for i in range(3)]

root = ET.parse(URDF).getroot()
print('URDF:', os.path.abspath(URDF))
links = {l.get('name'): l for l in root.findall('link')}
joints = {j.get('name'): j for j in root.findall('joint')}
children = {j.find('child').get('link') for j in joints.values()}
roots = [l for l in links if l not in children]
check(roots == ['base_link'], f'single root link base_link (found {roots})')
check(len(children) == len(joints) and all(j.find('parent').get('link') in links for j in joints.values()), f'{len(links)} links, {len(joints)} joints form a tree')

print('Inertials:')
for n, l in links.items():
    i = l.find('inertial')
    if i is None: continue
    m = float(i.find('mass').get('value')); I = i.find('inertia').attrib
    ixx, iyy, izz, ixy, ixz, iyz = (float(I[k]) for k in ('ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz'))
    d2 = ixx*iyy - ixy*ixy; d3 = ixx*(iyy*izz - iyz*iyz) - ixy*(ixy*izz - iyz*ixz) + ixz*(ixy*iyz - iyy*ixz)
    pd = ixx > 0 and d2 > 0 and d3 > 0
    tri = ixx + iyy >= izz*0.999 and iyy + izz >= ixx*0.999 and ixx + izz >= iyy*0.999
    check(m > 0 and pd and tri, f'{n}: m={m:.4f} kg, inertia positive definite and physical')

print('Meshes:')
def pkg_share(name):
    try:
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory(name)
    except Exception:
        return os.path.join(HERE, '..')          # running from the source tree
base = os.path.dirname(os.path.abspath(URDF)); missing = []
for mesh in root.iter('mesh'):
    f = mesh.get('filename')
    if f.startswith('package://'):
        _, _, pkg, rel = f.split('/', 3); p = os.path.join(pkg_share(pkg), rel)
    else:
        p = os.path.join(base, f)
    if not os.path.isfile(p): missing.append(f)
check(not missing, f'all mesh files present ({len(list(root.iter("mesh")))} referenced) {missing[:3]}')

# forward kinematics at the nominal stance, base_link at (0, 0, 0.157)
def fk(q):
    T = {'base_link': ([[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0, 0, 0.157])}
    todo = list(joints.values())
    while todo:
        for j in list(todo):
            p, c = j.find('parent').get('link'), j.find('child').get('link')
            if p not in T: continue
            o = j.find('origin'); xyz = vec(o.get('xyz') if o is not None else None); rpy = vec(o.get('rpy') if o is not None else None)
            R0, t0 = T[p]; R = mm(R0, rpy_R(*rpy)); t = add(t0, mv(R0, xyz))
            if j.get('type') in ('revolute', 'continuous'):
                R = mm(R, axis_R(vec(j.find('axis').get('xyz')), q.get(j.get('name'), 0.0)))
            T[c] = (R, t); todo.remove(j)
    return T
print('Nominal stance:')
T = fk(NOMINAL)
for s in ('left', 'right'):
    R, t = T[f'{s}_wheel_link']; r = float(links[f'{s}_wheel_link'].find('collision/geometry/cylinder').get('radius'))
    check(abs(t[2] - r) < 1e-3 and abs(t[0]) < 1e-3, f'{s} wheel axle at x={t[0]*1000:.2f} z={t[2]*1000:.2f} mm, tyre bottom z={(t[2]-r)*1000:.2f} mm')
M = 0; mc = [0, 0, 0]
for n, l in links.items():
    i = l.find('inertial')
    if i is None: continue
    m = float(i.find('mass').get('value')); c = vec(i.find('origin').get('xyz')); R, t = T[n]
    w = add(t, mv(R, c)); M += m; mc = [mc[k] + m*w[k] for k in range(3)]
cg = [x/M for x in mc]
check(abs(M - EXPECT_MASS) < 0.002, f'total mass {M*1000:.1f} g (CAD budget {EXPECT_MASS*1000:.1f} g)')
check(all(abs(cg[k] - EXPECT_COG[k]) < 0.0005 for k in range(3)), f'CoG ({cg[0]*1000:.1f}, {cg[1]*1000:.1f}, {cg[2]*1000:.1f}) mm, {(cg[2]-0.042)*1000:.1f} mm above the axle')
for n, q in NOMINAL.items():
    lim = joints[n].find('limit'); check(float(lim.get('lower')) < q < float(lim.get('upper')), f'{n} nominal {q} inside [{lim.get("lower")}, {lim.get("upper")}]')

print('Directions:')
Tz = fk({}); Rl = Tz['left_thigh_link'][0]
Tq = fk({'left_hip_joint': 0.3}); d = mv(Tq['left_shin_link'][0], [0, 0, -1])
check(d[0] < -0.2, '+hip swings the leg backward')
Tq = fk({'left_knee_joint': 0.5}); d = mv(Tq['left_shin_link'][0], [0, 0, -1])
check(d[0] > 0.2, '+knee folds the shin forward under a straight-down thigh (knee point goes backward)')
for s in ('left', 'right'):
    R = fk({f'{s}_wheel_joint': 0.1})[f'{s}_wheel_link'][0]; bottom = mv(R, [0, 0, -1])
    check(bottom[0] < 0, f'+{s} wheel: contact point moves backward, so the robot rolls forward')
if 'imu_link' in links:
    R = Tz['imu_link'][0]
    check([round(x) for x in mv(R, [1, 0, 0])] == [0, 0, 1] and [round(x) for x in mv(R, [0, 1, 0])] == [0, -1, 0] and [round(x) for x in mv(R, [0, 0, 1])] == [1, 0, 0],
          'imu_link: device x up, device y (top) toward -Y, device z (screen normal) forward')
for cam, fwd in (('rear_camera_1_optical_frame', -1), ('lidar_optical_frame', -1), ('front_camera_optical_frame', 1)):
    if cam in links:
        z = mv(Tz[cam][0], [0, 0, 1]); check(round(z[0]) == fwd, f'{cam} optical z looks {"+X (front)" if fwd > 0 else "-X (rear)"}')
print('\nRESULT:', 'PASS' if not fails else f'{len(fails)} FAILURE(S)')
sys.exit(1 if fails else 0)
