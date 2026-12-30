#!/usr/bin/env python3
"""The planner's elevation map for the replay: DERIVED, not recorded (ROS 1; run once, both planners read the same file).

  make_elevation.py <input dir>        needs a roscore, terrain_analysis and terrain_analysis_ext (AEDE bf0cba7), grid_map_msgs
GBPlanner plans nothing on the ground without an elevation map, and the recorded bags do not hold it. In a run it comes from the
same cloud through AEDE's terrainAnalysis and terrainAnalysisExt and skid_exploration's gbplanner_elevation_map.py. This runs
those three ROS 1 nodes on the recorded cloud and poses, one scan at a time, with the parameters of robot.launch, the
platform files and the run's profile for robot2 (ANYmal C), and stores every map they publish:
  elevation_t.npy  stamp ns     elevation_c.npy  centre x, y     elevation.npy  n x 125 x 125 float32 (grid_map's own order)
"""
import os
import subprocess
import sys
import time

import numpy as np
import rospy
import yaml
from grid_map_msgs.msg import GridMap
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import planner_replay as pr  # noqa: E402

ROS1 = os.path.abspath(os.path.join(pr.CONFIG, '..', '..', '..', '..', '..'))
# robot.launch's values for the ANYmal C; the run's SKID_NODECAY_DIS=0.0
ANALYSIS = dict(scanVoxelSize=0.05, noDecayDis=0.0, clearingDis=8.0, useSorting=False, quantileZ=0.25, considerDrop=True,
                limitGroundLift=False, maxGroundLift=0.15, clearDyObs=True, minDyObsAngle=0.0, minDyObsRelZ=-0.5,
                absDyObsRelZThre=0.2, minDyObsVFOV=-16.0, maxDyObsVFOV=16.0, minDyObsPointNum=1, noDataObstacle=False,
                noDataBlockSkipNum=0, minBlockPointNum=10, vehicleHeight=1.5, voxelPointUpdateThre=100,
                voxelTimeUpdateThre=2.0, minRelZ=-2.5, maxRelZ=1.0, disRatioZ=0.2)
EXT = dict(scanVoxelSize=0.1, decayTime=10.0, noDecayDis=0.0, clearingDis=30.0, useSorting=False, quantileZ=0.1,
           vehicleHeight=1.5, voxelPointUpdateThre=100, voxelTimeUpdateThre=2.0, lowerBoundZ=-2.5, upperBoundZ=1.0,
           disRatioZ=0.1, checkTerrainConn=True, terrainConnThre=0.5, ceilingFilteringThre=2.0, localTerrainMapRadius=4.0)


def stamp(t):
    return rospy.Time(t // pr.NS, t % pr.NS)


def main():
    folder = sys.argv[1]
    with open(os.path.join(ROS1, 'skid_hardware', 'config', 'navigation', 'anymal_c.yaml')) as f:
        platform = yaml.safe_load(f)
    with open(os.path.join(pr.CONFIG, 'skid_bridge.yaml')) as f:
        bridge = yaml.safe_load(f)
    R = pr.R
    rospy.set_param('/use_sim_time', True)
    rospy.set_param(R + 'terrainAnalysis', dict(ANALYSIS, **platform['terrainAnalysis']))
    rospy.set_param(R + 'terrainAnalysisExt', dict(EXT, **platform['terrainAnalysisExt']))
    rospy.set_param(R + 'gbplanner_elevation_map', dict(
        bridge, frame_id=pr.ROBOT + '/map', odometry_topic=R + 'state_estimation', cloud_topic=R + 'terrain_map_ext',
        extent_m=460.0))
    rospy.init_node('make_elevation', disable_signals=True)
    got = {'ext': None}
    maps = []
    rospy.Subscriber(R + 'terrain_map_ext', PointCloud2, lambda m: got.update(ext=m.header.stamp.to_nsec()), queue_size=10)

    def on_map(m):
        i = m.info
        maps.append((i.header.stamp.to_nsec(), i.pose.position.x, i.pose.position.y, np.array(m.data[0].data, np.float32)))
    rospy.Subscriber(R + 'gbplanner/elevation_map', GridMap, on_map, queue_size=10)
    clock = rospy.Publisher('/clock', Clock, queue_size=10)
    odom = rospy.Publisher(R + 'state_estimation', Odometry, queue_size=5, tcp_nodelay=True)
    scan = rospy.Publisher(R + 'registered_scan', PointCloud2, queue_size=5, tcp_nodelay=True)
    remap = ['/state_estimation:=' + R + 'state_estimation', '/registered_scan:=' + R + 'registered_scan',
             '/terrain_map:=' + R + 'terrain_map', '/terrain_map_ext:=' + R + 'terrain_map_ext', '__ns:=/' + pr.ROBOT]

    def find(package, name):
        return subprocess.check_output(['catkin_find', '--libexec', package, name], universal_newlines=True).split()[0]
    nodes = [subprocess.Popen([find('terrain_analysis', 'terrainAnalysis')] + remap + ['__name:=terrainAnalysis']),
             subprocess.Popen([find('terrain_analysis_ext', 'terrainAnalysisExt')] + remap + ['__name:=terrainAnalysisExt']),
             subprocess.Popen(['python3', os.path.join(ROS1, 'skid_exploration', 'scripts', 'gbplanner_elevation_map.py'),
                               '__ns:=/' + pr.ROBOT, '__name:=gbplanner_elevation_map'])]
    try:
        scans, body, sensor, points = pr.load(folder)
        while odom.get_num_connections() < 3 or scan.get_num_connections() < 2:
            clock.publish(Clock(clock=stamp(int(scans[0][0]) - pr.NS)))
            time.sleep(0.05)
        time.sleep(1.0)
        late = 0
        for k, (t, start, n) in enumerate(scans):
            t = int(t)
            pose = pr.sensor_pose(body[t], sensor)
            clock.publish(Clock(clock=stamp(t)))
            o = Odometry()
            o.header.stamp, o.header.frame_id = stamp(t), pr.ROBOT + '/map'
            pr.put(o.pose.pose, pose)
            odom.publish(o)
            time.sleep(0.003)
            xyz = pr.transform(pose, points[start:start + n])
            m = PointCloud2()
            m.header.stamp, m.header.frame_id = stamp(t), pr.ROBOT + '/map'
            m.height, m.width, m.point_step, m.row_step, m.is_dense = 1, n, 16, 16 * n, True
            m.fields = [PointField(c, 4 * i, PointField.FLOAT32, 1) for i, c in enumerate(('x', 'y', 'z', 'intensity'))]
            m.data = xyz.tobytes()
            scan.publish(m)
            end, tick = time.time() + 2.0, 0
            while tick < 9 or (got['ext'] != t and time.time() < end):     # both nodes loop at 100 Hz of simulated time
                if tick < 9:
                    tick += 1
                    clock.publish(Clock(clock=stamp(t + tick * 10000000)))
                time.sleep(0.002)
            late += got['ext'] is None or abs(got['ext'] - t) > 1000000
            if any(p.poll() is not None for p in nodes):
                raise RuntimeError('a terrain node ended at scan %d' % k)
            if k % 500 == 0:
                print('scan %d/%d, %d maps, %d scans without a terrain map' % (k, len(scans), len(maps), late), flush=True)
    finally:
        for p in nodes:
            p.terminate()
        for p in nodes:
            p.wait()
    np.save(os.path.join(folder, 'elevation_t.npy'), np.array([m[0] for m in maps], np.int64))
    np.save(os.path.join(folder, 'elevation_c.npy'), np.array([m[1:3] for m in maps]))
    side = int(round(len(maps[0][3]) ** 0.5))
    np.save(os.path.join(folder, 'elevation.npy'), np.array([m[3] for m in maps]).reshape(-1, side, side))
    print('%d elevation maps, %d x %d cells; %d of %d scans without a terrain map' % (len(maps), side, side, late, len(scans)))


if __name__ == '__main__':
    main()
