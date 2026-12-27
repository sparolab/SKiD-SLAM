"""Minimal Python client of the HERCULES buffered lockstep API (needs numpy and msgpack only). See INTERFACE.md."""
import json, socket
import msgpack, numpy as np

class Hercules:
    def __init__(s, port=41451, host='127.0.0.1', timeout=120):
        s.s = socket.create_connection((host, port), timeout=timeout); s.s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.id = 0; s.u = msgpack.Unpacker(raw=False, max_buffer_size=1 << 30)
    def call(s, method, *a):
        s.id += 1; s.s.sendall(msgpack.packb([0, s.id, method, list(a)], use_bin_type=True))
        while True:
            for m in s.u:
                if m[1] == s.id:
                    if m[2]: raise RuntimeError('%s: %s' % (method, m[2]))
                    return m[3]
            d = s.s.recv(1 << 22)
            if not d: raise ConnectionError('simulator closed the connection')
            s.u.feed(d)
    def time_ns(s): return s.call('getLockstepTime')
    @staticmethod
    def _samples(r, cols): return dict(r, t=np.frombuffer(r['t'], '<u8'), data=np.frombuffer(r['data'], '<f8').reshape(-1, cols))
    def imu_since(s, vehicle, t_ns): return s._samples(s.call('getImuSince', vehicle, int(t_ns)), 6)      # gyro xyz [rad/s], specific force xyz [m/s2], FRD
    def pose_since(s, vehicle, t_ns): return s._samples(s.call('getPoseSince', vehicle, int(t_ns)), 13)   # p xyz, q wxyz, v world xyz, w body xyz
    def lidar_since(s, vehicle, t_ns):
        r = s.call('getLidarSince', vehicle, int(t_ns))
        for c in r['scans']:
            c['xyz'] = np.frombuffer(c['xyz'], '<f4').reshape(-1, 3)                                       # sensor frame FRD [m]
            c['channel'] = np.frombuffer(c['channel'], '<u2'); c['column'] = np.frombuffer(c['column'], '<u2')
        return r
    def command(s, vehicle, vx=0.0, vy=0.0, vz=0.0, yaw_rate=0.0, world_frame=False):
        return s.call('setCommand', vehicle, float(vx), float(vy), float(vz), float(yaw_rate), bool(world_frame))
    def info(s): return json.loads(s.call('getHerculesInfo'))
    def status(s): return json.loads(s.call('getHerculesStatus'))
    def distances(s): return json.loads(s.call('getRobotDistances'))   # pairwise centre distance and gap: now, minimum, overlap time
    def map_objects(s): return json.loads(s.call('getHerculesMapObjects'))
    def trace(s, origins, dirs, range_m=100.0, complex=True):
        """Map frame (z up). Returns range [m] (<0 miss) and the hit object index (-1 other, -2 ground)."""
        b = s.call('herculesTraceRays', np.hstack([origins, dirs]).astype('<f8').tobytes(), float(range_m), bool(complex))
        a = np.frombuffer(b, '<f4').reshape(-1, 2); return a[:, 0], a[:, 1].astype(int)

def ned_to_zup(v): return np.asarray(v) * np.array([1, -1, -1])           # world and body/sensor vectors
def quat_ned_to_zup(q): return np.asarray(q) * np.array([1, 1, -1, -1])   # w x y z
