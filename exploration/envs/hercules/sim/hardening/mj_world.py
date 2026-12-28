"""MuJoCo world of one ground robot: robot model + the static objects of the map JSON (same poses as in Unreal).
Map frame = MuJoCo world frame: z up, metres, x east, y north. Rotation yaw * pitch * roll, intrinsic (z, y, x)."""
import json, math, os
import mujoco
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
MENAGERIE = os.environ.get('GO2_MENAGERIE', '/work/go2/menagerie')
FRICTION = {'go2': 0.8, 'husky': float(os.environ.get('HUSKY_MU', '0.55'))}   # Husky: Wong sliding friction, gravel

def ypr_quat(yaw, pitch, roll):
    q = np.array([1.0, 0, 0, 0])
    for a, ax in ((yaw, (0, 0, 1.0)), (pitch, (0, 1.0, 0)), (roll, (1.0, 0, 0))):
        r, o = np.zeros(4), np.zeros(4); mujoco.mju_axisAngle2Quat(r, np.array(ax), math.radians(a)); mujoco.mju_mulQuat(o, q, r); q = o
    return q

def world_xml(robot, m, timestep):
    mu = FRICTION[robot]; c = 'friction="%g 0.02 0.01" priority="1" condim="3"' % mu
    # Husky: compliant (pneumatic) tyre contact. With MuJoCo's stiff default only 2-4 of the 8 wheel-edge contacts carry load, they chatter,
    # and the robot turns at 45 % of the commanded rate; with this contact all 8 stay loaded.
    if robot == 'husky': c += ' solref="0.04 1" solimp="0.3 0.95 0.02"'
    g = ['<geom name="floor" type="plane" size="0 0 0.05" pos="0 0 %g" %s/>' % (m.get('ground', {}).get('z', 0.0), c)]
    for i, b in enumerate(m.get('boxes', [])):
        s, shape = b['size'], b.get('shape', 'box')
        if shape == 'cylinder':
            assert abs(s[0] - s[1]) < 1e-9, 'cylinder %s: size x and y (diameter) differ' % b.get('name')
            size = '%.9g %.9g' % (s[0] / 2, s[2] / 2)
        else: size = '%.9g %.9g %.9g' % tuple(x / 2 for x in s)
        q = ypr_quat(b.get('yaw_deg', 0.0), b.get('pitch_deg', 0.0), b.get('roll_deg', 0.0))
        g.append('<geom name="map_%d" type="%s" pos="%.9g %.9g %.9g" quat="%.12g %.12g %.12g %.12g" size="%s" %s/>' % (i, shape, *b['center'], *q, size, c))
    inc = os.path.join(MENAGERIE, 'go2.xml') if robot == 'go2' else os.path.join(HERE, 'husky.xml')
    mesh = '<compiler meshdir="%s"/>' % os.path.join(MENAGERIE, 'assets') if robot == 'go2' else ''
    return ('<mujoco model="%s world"><include file="%s"/>%s<option timestep="%g"/><worldbody>%s</worldbody>'
            '<sensor><gyro name="imu_gyro" site="imu"/><accelerometer name="imu_acc" site="imu"/></sensor></mujoco>' % (robot, inc, mesh, timestep, '\n'.join(g)))

def build(robot, m, timestep=0.001):
    model = mujoco.MjModel.from_xml_string(world_xml(robot, m, timestep))
    model.opt.gravity[2] = -9.80665   # same gravity as the drone in AirSim
    model.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    # Default libccd (MPR) pushes along the line between the geom centres: against a large box the wheel sees a horizontal normal, i.e. even a
    # 2 cm step acts as a wall. The native GJK/EPA solver returns the true minimum-depth normal.
    model.opt.enableflags |= int(mujoco.mjtEnableBit.mjENBL_NATIVECCD)
    model.opt.cone = mujoco.mjtCone.mjCONE_ELLIPTIC; model.opt.impratio = 100
    return model, mujoco.MjData(model)

def load_map(path): return json.load(open(path)) if path else {'boxes': [], 'ground': {'z': 0.0}}
