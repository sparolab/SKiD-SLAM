"""Client of the simulator's buffered calls (msgpack-rpc over TCP, INTERFACE.md, Calls). No ROS here."""
import json
import socket

import msgpack
import numpy as np


class SimulatorGone(RuntimeError):
    pass


class LostData(RuntimeError):
    pass


class Client:
    def __init__(self, port, host='127.0.0.1', timeout=20.0):
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.unpacker = msgpack.Unpacker(raw=False, max_buffer_size=1 << 30)
        self.id = 0

    def call(self, method, *args):
        self.id += 1
        try:
            self.sock.sendall(msgpack.packb([0, self.id, method, list(args)], use_bin_type=True))
            while True:
                for m in self.unpacker:
                    if m[1] == self.id:
                        if m[2]:
                            raise RuntimeError('%s: %s' % (method, m[2]))
                        return m[3]
                data = self.sock.recv(1 << 22)
                if not data:
                    raise SimulatorGone('the simulator closed the connection')
                self.unpacker.feed(data)
        except OSError as e:
            raise SimulatorGone('%s: %s' % (method, e))

    def close(self):
        self.sock.close()


class Stream:
    """One buffered stream of one vehicle: asks for everything newer than the last sample and proves that nothing is missing."""

    def __init__(self, client, method, vehicle, start_ns, period_ns):
        self.client, self.method, self.vehicle, self.last, self.period = client, method, vehicle, int(start_ns), int(period_ns)
        self.seq = None
        self.count = 0

    def check(self, dropped, first_seq, stamps):
        """Raises LostData unless the reply continues the last one without a hole."""
        name = '%s %s' % (self.method, self.vehicle)
        if dropped:
            raise LostData('%s: the simulator dropped %d samples' % (name, dropped))
        if not len(stamps):
            return
        if self.seq is not None and first_seq != self.seq + 1:
            raise LostData('%s: sequence %d follows %d' % (name, first_seq, self.seq))
        steps = np.diff(np.asarray(stamps, dtype=np.int64))
        if (steps != self.period).any() or (self.seq is not None and int(stamps[0]) - self.last != self.period):
            raise LostData('%s: stamps are not %d ns apart' % (name, self.period))
        self.seq = first_seq + len(stamps) - 1
        self.last = int(stamps[-1])
        self.count += len(stamps)

    def samples(self, columns):
        r = self.client.call(self.method, self.vehicle, self.last)
        t = np.frombuffer(r['t'], '<u8')
        d = np.frombuffer(r['data'], '<f8').reshape(-1, columns)
        self.check(r['dropped'], r['first_seq'], t)
        return int(r['now']), t, d

    def scans(self):
        r = self.client.call(self.method, self.vehicle, self.last)
        s = r['scans']
        self.check(r['dropped'], r['first_seq'], [c['t'] for c in s])
        return int(r['now']), [(int(c['t']), np.frombuffer(c['xyz'], '<f4').reshape(-1, 3), np.frombuffer(c['channel'], '<u2'),
                                np.frombuffer(c['column'], '<u2')) for c in s]


def info(client):
    return json.loads(client.call('getHerculesInfo'))


def status(client):
    return json.loads(client.call('getHerculesStatus'))
