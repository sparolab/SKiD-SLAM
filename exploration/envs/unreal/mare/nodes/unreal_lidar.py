#!/usr/bin/env python3
"""An UnrealLidarCam's TCP stream -> lidar/points (PointCloud2 with x y z intensity ring column, frame lidar, stamped with the
scan's simulation time), as GNC's component_lidar does. Used for the humanoids always, for the rovers instead of
component_lidar with the option lidar_pixel_centres.

el_min / el_max (deg) keep the rows of the modelled sensor: the Unreal one is symmetric about its horizontal plane.

pixel_centres: UnrealLidarCam reads a beam's range from the nearest pixel of a depth image but places the point on the beam.
Seen at a grazing angle that puts the ground centimetres too high or low (Mid-360 pattern: 2-6 cm at 6-30 m), in a pattern
that moves with the sensor, and FAST-LIO follows it. With pixel_centres every point lies on the ray of the pixel that was
read, 1 mm from the terrain. For 360 deg patterns; others pass unchanged.

The rows are stored rotated by row % 4 columns (ring and column fields stay with their points): FAST-LIO keeps every 4th
point, which in a plain row-by-row cloud of 1024 columns is the same 256 columns in every row."""
import math
import queue
import socket
import struct
import threading

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField

HEAD = struct.Struct('<4sBBHQdffIIII')
F = PointField
FIELDS = [F(name=n, offset=4 * i, datatype=F.FLOAT32, count=1) for i, n in enumerate(('x', 'y', 'z', 'intensity'))] + \
         [F(name='ring', offset=16, datatype=F.UINT16, count=1), F(name='column', offset=18, datatype=F.UINT16, count=1)]


def pixel_rays(cols, rows, vfov, oversampling=1.5):
    """(rows, cols, 3): the point the depth image saw per metre of published range, in the sensor frame (x forward, y left).
    The geometry of UnrealLidarCam's SetUpGpu for a 360 deg scan: four captures of 92 deg."""
    focal = oversampling / math.radians(min(360.0 / cols, vfov / (rows - 1)))
    half_w = math.tan(math.radians(46.0))
    half_h = math.tan(math.radians(vfov / 2 + 1)) / math.cos(math.radians(46.0))
    w, h = max(16, math.ceil(2 * focal * half_w)), max(16, math.ceil(2 * focal * half_h))
    focal = w / 2 / half_w
    az = np.radians(180.0 - np.arange(cols) * 360.0 / cols)
    el = np.radians(np.linspace(vfov / 2, -vfov / 2, rows))[:, None]
    sector = np.clip(np.floor(np.arange(cols) * 4 / cols), 0, 3)
    centre = np.radians(180.0 - (sector + 0.5) * 90.0)
    x, y, z = np.cos(el) * np.cos(az - centre), np.cos(el) * np.sin(az - centre), np.sin(el) * np.ones(cols)
    u, v = np.floor(w / 2 - focal * y / x), np.floor(h / 2 - focal * z / x)          # the pixel that is read
    y, z = -x * (u + 0.5 - w / 2) / focal, -x * (v + 0.5 - h / 2) / focal
    return np.stack([np.cos(centre) * x - np.sin(centre) * y, np.sin(centre) * x + np.cos(centre) * y, z], -1).astype(np.float32)


class Lidar(Node):
    def __init__(self):
        super().__init__('unreal_lidar')
        gp = lambda n, d: self.declare_parameter(n, d).value
        self.el = (gp('el_min', -90.0), gp('el_max', 90.0))
        self.pixel_centres, self.rays = gp('pixel_centres', False), None
        self.pub = self.create_publisher(PointCloud2, 'lidar/points', 10)
        self.server = socket.create_server(('127.0.0.1', gp('port', 3007)), backlog=1)
        # Unreal drops a scan when two wait for this end: one thread only reads, the other publishes.
        self.scans = queue.Queue()
        threading.Thread(target=self.serve, daemon=True).start()
        threading.Thread(target=self.publish_all, daemon=True).start()

    @staticmethod
    def read(conn, n):
        buf = bytearray(n); view = memoryview(buf); got = 0
        while got < n:
            k = conn.recv_into(view[got:])
            if k == 0:
                raise ConnectionError('Unreal closed the link')
            got += k
        return buf

    def serve(self):
        while rclpy.ok():
            conn, _ = self.server.accept()
            self.get_logger().info('Unreal connected')
            try:
                while True:
                    h = HEAD.unpack(self.read(conn, HEAD.size))
                    if h[0] != b'LIDR' or h[1] != 1 or h[11] != 20 or h[10] != h[8] * h[9]:
                        raise ConnectionError('bad scan header %s' % (h,))
                    self.scans.put((h, self.read(conn, h[10] * h[11])))
            except OSError as e:
                self.get_logger().info(str(e))
            conn.close()

    def publish_all(self):
        while rclpy.ok():
            self.publish(*self.scans.get())

    def publish(self, h, data):
        stamp, vfov, cols, rows, step = h[5], h[7], h[8], h[9], h[11]
        el = np.linspace(vfov / 2, -vfov / 2, rows)            # row 0 is the top one
        keep = np.flatnonzero((el >= self.el[0] - 1e-3) & (el <= self.el[1] + 1e-3))
        first, n = int(keep[0]), len(keep)
        a = np.frombuffer(data, np.uint8).reshape(rows, cols, step)[first:first + n].copy()
        if self.pixel_centres and h[6] > 359.9:
            if self.rays is None or self.rays[0] != (cols, rows, vfov):
                self.rays = ((cols, rows, vfov), pixel_rays(cols, rows, vfov))
            xyz = a[:, :, :12].view(np.float32)
            xyz[...] = np.linalg.norm(xyz, axis=-1, keepdims=True) * self.rays[1][first:first + n]
        if first:
            a[:, :, 16:18].view('<u2')[...] -= first          # rings from 0
        a = a[np.arange(n)[:, None], (np.arange(cols) - np.arange(n)[:, None] % 4) % cols]
        m = PointCloud2(height=n, width=cols, fields=FIELDS, is_bigendian=False, point_step=step, row_step=step * cols, is_dense=False)
        ns = round(stamp * 1e9)
        m.header.stamp.sec, m.header.stamp.nanosec = divmod(ns, 1_000_000_000)
        m.header.frame_id = 'lidar'
        m.data = a.tobytes()
        self.pub.publish(m)


rclpy.init()
rclpy.spin(Lidar())
