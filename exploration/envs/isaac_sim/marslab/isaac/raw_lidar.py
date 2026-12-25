"""Lidar scans from the RTX renderer's raw output (annotator GenericModelOutput), for the humanoid and, by option, the
rovers.

MarsLab publishes a rover's scan with Isaac Sim's ROS 2 lidar helper, which collects whole turns in the node
IsaacCreateRTXLidarScanBuffer. About 1 scan in 1300 came out with half of its points turned by 180 deg about the lidar
axis; one such scan puts the rover's own body into the planner's map in front of the rover. The same node returns only
half of the points' timestamps. The raw output has direction, range and firing time of every return.

lidar_source (config/run.yaml, environment LIDAR_SOURCE in the simulator):
  buffer  MarsLab's publisher on lidar/points: x y z
  raw     this module on lidar/points: x y z time (time = seconds after the header stamp, the scan's start)
  both    raw, and MarsLab's publisher on lidar/points_buffer (tools/lidar_flip_test.py compares them)
"""
from __future__ import annotations

import logging
import math

import numpy as np

LOG = logging.getLogger('marslab.lidar')
SOURCES = ('buffer', 'raw', 'both')


class ScanAssembler:
    """Points with firing times, render frame by render frame -> whole scans of one lidar period."""

    def __init__(self, rate_hz):
        self.period = 1.0 / rate_hz
        self.parts, self.start = [], None

    def add(self, xyz, t):
        """xyz (N, 3) and times t (N,) [s] of one frame -> list of finished (start, xyz, t - start)."""
        done = []
        if not len(t):
            return done
        if self.start is None or t.min() < self.start - self.period:   # first frame, or the lidar clock was reset
            self.start, self.parts = float(t.min()), []
        self.parts.append((xyz, t))
        newest = float(t.max())
        while newest >= self.start + self.period:
            xyz, t = np.concatenate([p[0] for p in self.parts]), np.concatenate([p[1] for p in self.parts])
            now = t < self.start + self.period
            if now.any():
                order = np.argsort(t[now], kind='stable')
                done.append((self.start, xyz[now][order], t[now][order] - self.start))
            self.parts = [(xyz[~now], t[~now])]
            self.start += self.period
        return done


def cartesian(azimuth_deg, elevation_deg, distance):
    az, el = np.radians(azimuth_deg), np.radians(elevation_deg)
    return np.stack([distance * np.cos(el) * np.cos(az), distance * np.cos(el) * np.sin(az), distance * np.sin(el)], 1)


class Thin:
    """Keeps every k-th ring and every m-th column of a profile with more rays than wanted."""

    def __init__(self, elevations_deg, columns, rate_hz, rings_step, columns_step):
        self.rings = np.unique(np.round(np.asarray(elevations_deg, float), 4))
        self.column_ns, self.steps, self.first = 1e9 / rate_hz / columns, (rings_step, columns_step), None

    def __call__(self, elevation_deg, t_ns):
        """Mask of the returns to keep; t_ns: firing times on the lidar's clock (a column fires at once)."""
        if self.first is None:
            self.first = int(t_ns.min())
        ring = np.searchsorted((self.rings[1:] + self.rings[:-1]) / 2, elevation_deg)
        column = np.rint((t_ns - self.first) / self.column_ns).astype(np.int64)
        return (ring % self.steps[0] == 0) & (column % self.steps[1] == 0)


class RawLidar:
    """Publishes one LidarRtx's scans. The lidar must have the annotator GenericModelOutput attached."""

    def __init__(self, node, topic, lidar, rate_hz, name, thin=None):
        from sensor_msgs.msg import PointCloud2
        self.lidar, self.name, self.thin = lidar, name, thin
        self.pub = node.create_publisher(PointCloud2, topic, 5)
        self.scans = ScanAssembler(rate_hz)
        self.newest, self.offset, self.frames, self.sent = -1, -math.inf, 0, 0

    def read(self):
        """(xyz, sim times) of the newest render frame, or None when there is no new one."""
        from isaacsim.sensors.rtx import get_gmo_data

        current = self.lidar.get_current_frame()
        raw = current.get('GenericModelOutput')
        if raw is None or not len(raw):
            return None
        frame = get_gmo_data(raw)
        n, start = int(frame.numElements), int(frame.timestampNs)
        if not n or start == self.newest:
            return None
        self.newest = start
        # The lidar clock runs ahead of the simulation time by a constant that differs per start. rendering_time is the
        # simulation time of the frame's start, now and then one frame later: the largest difference is the constant
        # (sensor pose at the frame's start against the robot's: 0.1 mm).
        self.frames += 1
        offset = start * 1e-9 - current['rendering_time']
        if offset > self.offset + 1e-4:
            if self.frames > 10:
                LOG.warning('%s: lidar clock moved by %.3f s', self.name, offset - self.offset)
            self.offset = offset
        if self.frames <= 5:
            return None
        # np.array copies: the renderer reuses its buffer for the next frame.
        distance = np.array(frame.z)[:n]
        hit = distance > 0
        fired = start + np.array(frame.timeOffSetNs)[:n].astype(np.int64)
        if self.thin is not None:
            hit &= self.thin(np.array(frame.y)[:n], fired)
        xyz = cartesian(np.array(frame.x)[:n][hit], np.array(frame.y)[:n][hit], distance[hit]).astype(np.float32)
        return xyz, fired[hit] * 1e-9 - self.offset

    def publish(self):
        from marslab.ros2_bridge.timestamp import ros_stamp_from_ns
        from sensor_msgs.msg import PointCloud2, PointField

        frame = self.read()
        if frame is None:
            return
        for start, xyz, dt in self.scans.add(*frame):
            data = np.empty((len(xyz), 4), np.float32)
            data[:, :3], data[:, 3] = xyz, dt
            m = PointCloud2(height=1, width=len(xyz), is_bigendian=False, is_dense=True, point_step=16,
                            row_step=16 * len(xyz), data=data.tobytes(), fields=[
                                PointField(name=k, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                                for i, k in enumerate(('x', 'y', 'z', 'time'))])
            m.header.stamp, m.header.frame_id = ros_stamp_from_ns(max(0, int(start * 1e9))), 'lidar_link'
            self.pub.publish(m)
            self.sent += 1
            if self.sent % 300 == 0:
                LOG.info('%s: %d lidar scans published, the last starts at %.3f s', self.name, self.sent, start)


def install(source):
    """Make MarsLab publish its rovers' lidar from the raw output. Call before MarsLab assembles the scene."""
    if source not in SOURCES:
        raise SystemExit(f'lidar_source must be one of {", ".join(SOURCES)}, got {source!r}')
    if source == 'buffer':
        return
    from marslab.ros2_bridge import sensor_graph
    from marslab.runtime import main_loop, post_reset
    from marslab.sensors import sensor_spawner

    spawn, graph, bridge, step = (sensor_spawner.spawn_lidar_3d, sensor_graph.build_sensor_graph,
                                  post_reset._build_bridge, main_loop._publish_rover_step)

    def spawn_lidar_3d(stage, cfg, path):
        handles = spawn(stage, cfg, path)
        handles.lidar.attach_annotator('GenericModelOutput')
        return handles

    def build_sensor_graph(ros2_cfg, camera_acquisition, lidar_3d_acquisition, *args, **kwargs):
        if source == 'raw':
            lidar_3d_acquisition = None      # no lidar helper in the graph
        else:
            ros2_cfg = {**ros2_cfg, 'topics': {**ros2_cfg['topics'], 'lidar': ros2_cfg['topics']['lidar'] + '_buffer'}}
        return graph(ros2_cfg, camera_acquisition, lidar_3d_acquisition, *args, **kwargs)

    def build_bridge(rover, pre_reset, *args):
        b = bridge(rover, pre_reset, *args)
        acquisition = pre_reset.sensors.lidar_3d_acquisition
        if acquisition is not None:
            ns = rover.ros2.namespace
            b.node.raw_lidar = RawLidar(b.node, f'/{ns}/{rover.ros2.topics.lidar}', acquisition.lidar,
                                        rover.sensors.lidar_3d.rotation_rate_hz, ns)
        return b

    def publish_rover_step(ctx, stamp_ns, steps):
        step(ctx, stamp_ns, steps)
        raw = getattr(ctx.odom_ctx.node, 'raw_lidar', None) if ctx.odom_ctx is not None else None
        if raw is not None:
            raw.publish()

    sensor_spawner.spawn_lidar_3d = spawn_lidar_3d
    sensor_graph.build_sensor_graph = build_sensor_graph
    post_reset._build_bridge = build_bridge
    main_loop._publish_rover_step = publish_rover_step
    LOG.info('Rover lidar from the raw renderer output%s', '' if source == 'raw' else ', MarsLab\'s on lidar/points_buffer')
