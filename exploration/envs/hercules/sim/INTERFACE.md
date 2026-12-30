# Interface of the simulator (version 3)

Calls, data layout, stamps, frames, noise and measured limits. Start, options and exit codes: README.md. "Tested" means tested on the machine named in README.md, with -nullrhi (no rendering).
**Not tested:** a C++ client; rendering mode. Connect to 127.0.0.1 on the host (the container uses the host network).

## Vehicles
| robot | vehicle name | port (interface) | commands used |
|---|---|---|---|
| robot1 Husky | `Husky1` | 41452 | vx, yaw_rate |
| robot2 Go2 | `Go2` | 41453 | vx, vy, yaw_rate |
| robot3 drone | `Drone1` | 41451 | vx, vy, vz, yaw_rate |

The calls below work on all three ports for any vehicle; `robot1`, `robot2`, `robot3` are accepted as names too. One TCP connection serves its calls one after the other; use one connection per thread.

## Clock and stamps
One clock, uint64 nanoseconds, starts at exactly 1.000000000 s, steps by exactly 5 000 000 ns. Nothing is stamped with wall time.

| message | stamped by | meaning of the stamp |
|---|---|---|
| clock (`getLockstepTime`, field `now`) | lockstep clock | last finished 5 ms step. Every sample with stamp <= now is already readable |
| IMU | lockstep clock | end of the 5 ms interval; the values are means over that interval (integrating them gives the pose change exactly) |
| pose | lockstep clock | state at exactly that time |
| LiDAR | lockstep clock | time of the one pose from which the whole scan was cast (no motion distortion); the scan carries that body pose |
| command | lockstep clock | setCommand returns the clock at which it was stored; the 0.5 s timeout counts from there, in lockstep time (not wall time) |

A command acts on the drone at the next 5 ms step and on Husky/Go2 15-35 ms later (commands are taken once per 20 ms control step, one step ahead).

### Scans: do not deskew
**All points of a scan belong to the scan stamp `t` and to the one body pose sent with it. There is no per-point time. Readers must not deskew (motion-compensate) them;
switch deskewing off in the odometry.** A real spinning or Mid-360 LiDAR measures its points over about 100 ms while the robot moves; this motion distortion is **not
simulated**. That is an idealisation and has to be stated with every result.

## Robots among each other
| observer -> other | visible in the observer's LiDAR, default | with `--robot-bodies` | the two can collide |
|---|---|---|---|
| Husky -> Go2 | no (read from the code) | yes, box (tested) | no (read from the code) |
| Husky -> drone | yes, its mesh (tested) | yes, box (tested) | no (tested: flown through) |
| Go2 -> Husky | no (read from the code) | yes, box (tested) | no (read from the code) |
| Go2 -> drone | yes, its mesh (tested) | yes, box (tested) | no (tested: flown through) |
| drone -> Husky | no (read from the code) | yes, box (tested) | no (tested: flown through) |
| drone -> Go2 | no (read from the code) | yes, box (tested) | no (tested: flown through) |

**`--robot-bodies`** (default off) shows every robot as one solid box at its true pose of the scan stamp, exact to 0.2 mm. A robot never sees its own box. The boxes exist only for
the LiDAR rays: they do not push or block anything, and the motion is bit-identical with and without them. The drone's mesh is then replaced by its box; without the option its mesh is
drawn two 5 ms steps late in Unreal (read from the code), about 1 cm off per m/s of its speed. Points on robots are not marked in the scan; `getHerculesStatus` counts them per robot
(`last_scan_points_on_robots`). LiDARs and other parts on top of the robots are not in the boxes.

| robot | box: length, width, height m | box centre in the body frame (forward, left, up) m | source |
|---|---|---|---|
| Husky1 | 0.99, 0.67, 0.39 | 0, 0, 0.0627 | Clearpath overall size; wheels on the ground |
| Go2 | 0.70, 0.31, 0.40 | 0, 0, -0.117 | Unitree standing size; legs included, so the box is fuller than the robot |
| Drone1 | 0.98, 0.98, 0.30 | 0, 0, -0.043 | bounding box of the visible AirSim quadrotor mesh, measured with rays |

**Limit: Husky and Go2 do not collide with each other or with the drone.** Each ground robot has its own MuJoCo world, and the boxes above are not solid for physics, so two robots
can pass through each other. Check every run with the distance output below. All three collide with the map (Husky and Go2: tested on steps, kerbs and slopes; drone: only landing tested).

### Robot distances (always computed, every 5 ms step, also without `--robot-bodies`)
```
getRobotDistances() -> JSON string: {t_ns, from_t_ns, final, bodies_in_lidar, pairs: [ {a, b, centre_distance_m, gap_m, overlapping, min_gap_m, min_gap_t_ns,
                                      min_centre_distance_m, min_centre_distance_t_ns, overlap_time_s, overlap_steps, overlap_episodes, first_overlap_t_ns, last_overlap_t_ns} ]}
```
- Stamp: lockstep clock. `centre_distance_m` is between the box centres (not the body origins). `gap_m` is between the closest points of the two boxes above; **0 = touching or overlapping**
  (no depth is given). Minimum and overlap time cover every step since the start, so a slow reader cannot miss an overlap.
- Files in the run folder: `robot_distances.json` (the reply above; rewritten twice per second; `"final": true` once the run ended properly, also after Ctrl-C/SIGTERM and after a dead Go2 or
  Husky process) and `robot_distances.csv` (centre distance and gap at 10 Hz).
- `herculesFinish()` ends the run at the next step and writes the last files; launch.sh calls it itself. After it the clock stands still and the buffers can still be read. Do not call it from a reader.

## Noise options (off by default)
| option | meaning |
|---|---|
| `--noise-preset noise_datasheet` | data-sheet values for all three robots, IMU and LiDAR (hardening/presets/); a file of your own works too; switches the noise on. Copy in `<run>/noise_preset.json` |
| `--imu-noise`, `--imu-noise-params k=v,...` | all robots: `gyro_density, acc_density, gyro_bias_walk, acc_bias_walk`, and the start bias: `gyro_bias_std, acc_bias_std` (drawn once per axis and robot from `--seed`) or `gyro_bias=x/y/z, acc_bias=x/y/z` (constant; forward, right, down) |
| `--imu-noise-husky/-go2/-drone k=v,...` | one robot only; `off` switches it off |
| `--lidar-husky/-go2/-drone range_noise_m=0.02` | Gaussian noise on the range, along the ray, same value at all ranges |

Later wins: preset, `--imu-noise-params`, `--imu-noise-<robot>`. The default values of `--imu-noise-params` are placeholders, not data-sheet values.
Each robot and each sensor has its own random generator; the same `--seed` gives identical samples. True bias over time: `<run>/imu_true_bias_<vehicle>.csv` (10 Hz, first row = start bias; forward, right, down).
Noise changes only getImuSince and getLidarSince: the true motion with and without noise was bit-identical in a 70 s run.

## Frames (one rule)
Map file: z up, x east, y north. Replies and commands use AirSim's convention: **world NED with the map axes: x = map x, y = -map y, z = -map z; origin = map origin**
(no spawn offsets, no map offset). Body and sensor frames: x forward, y right, z down.
To z up (map / forward-left-up): vectors (x, -y, -z); quaternion w x y z -> (w, x, -y, -z). The same rule for world, body and sensor.
Positive yaw_rate in setCommand is therefore clockwise seen from above (ROS yaw_rate = -yaw_rate; ROS vy = -vy, vz = -vz).

## Calls (msgpack-rpc, all positional)
```
getLockstepTime() -> uint64 ns
getImuSince  (vehicle: str, t_ns: uint64) -> {now, count, dropped, first_seq, t: bin, data: bin}
    t = uint64[count]; data = float64[count][6]: gyro x y z [rad/s], specific force x y z [m/s2] (at rest z = -9.81)
getPoseSince (vehicle, t_ns)              -> same map; data = float64[count][13]:
    position xyz [m, world], quaternion wxyz (body -> world), linear velocity xyz [m/s, world], angular velocity xyz [rad/s, body]
getLidarSince(vehicle, t_ns)              -> {now, count, dropped, first_seq, scans: [ {seq, t, n, pose: [x y z qw qx qy qz], xyz: bin, channel: bin, column: bin} ]}
    xyz = float32[n][3] sensor frame [m]; channel, column = uint16[n] (0 = lowest elevation; column 0 = azimuth -180 deg, straight back; columns grow counter-clockwise seen from above, so column N/2 looks forward and 3N/4 to the left). Misses are left out.
    pose = BODY pose of the cast (world NED); sensor pose = body pose * mount
setCommand(vehicle, vx, vy, vz, yaw_rate, world_frame: bool) -> uint64 ns      m/s, rad/s
    world_frame=false: axes of the robot heading (forward, right, down). true: world NED, drone only.
getHerculesInfo()   -> JSON string: mounts, IMU positions, buffer sizes, LiDAR patterns, map
getHerculesStatus() -> JSON string: ready, now_ns, rtf, per robot: imu_seq, scan_seq, command_active, command_timeouts, fallen, falls, standing
```
All bin fields are little-endian. "Since" means stamp > t_ns: pass the last stamp you received.

## Rates and buffers: what happens when a reader falls behind
| stream | rate | buffer | when full |
|---|---|---|---|
| IMU | 200 Hz | 12000 samples = 60 s | oldest dropped |
| pose | 200 Hz | 12000 samples = 60 s | oldest dropped |
| LiDAR | 10 Hz | 50 scans = 5 s | oldest dropped |

Seconds are lockstep seconds. The simulator does not wait for readers. The reply says exactly what was lost:
`dropped` = number of samples newer than t_ns that were already overwritten (0 = nothing lost), and `first_seq` = sequence number of the first
sample in the reply (consecutive after it), so `first_seq - (last seq you had) - 1 == dropped`. Reading does not remove samples; several readers are independent.
With t_ns = 0 on a long-running simulator `dropped` counts everything since the start: begin with `getLockstepTime()`.
Sizes: `--sample-buffer-s`, `--scan-buffer-s`.

## Robots
| robot | body origin above ground, standing | body -> IMU (forward, left, up) m | body -> LiDAR (forward, left, up) m, no rotation | default LiDAR |
|---|---|---|---|---|
| Husky1 | 0.124 | 0.19, 0, 0.149 | 0, 0, 0.45 | 64 ch, -22.5..22.5 deg, 1024 columns |
| Go2 | 0.317 | -0.02557, 0, 0.04232 | 0, 0, 0.15 | 40 ch, -7..52 deg, 512 columns (20480 rays) |
| Drone1 | 0.193 | 0, 0, 0 | 0, 0, 0.15 | 40 ch, -7..52 deg, 512 columns (20480 rays) |

IMU and LiDAR axes are parallel to the body axes. Range 60 m, no minimum range. IMU noise and LiDAR range noise are off (`--imu-noise`).
In z up the frames table's rule gives IMU at rest = (0, 0, +9.81).
Drone: arms itself at the first setCommand; climb with vz < 0. It holds its position after a timeout.
Go2: stands by joint PD at zero command, walks above 0.05 m/s or 0.1 rad/s, and stands again 0.3 s after the command returns to zero.
Who sees and who hits whom, and the distances between robots: see "Robots among each other".

## Minimal Python example (needs numpy, msgpack; client: hardening/hercules_client.py)
```python
import time
from hercules_client import Hercules, ned_to_zup, quat_ned_to_zup
h = Hercules(port=41453)
t_imu = t_pose = t_scan = h.time_ns()
while True:
    h.command('Go2', vx=0.5)                       # at >= 2 Hz of lockstep time, else the robot stops
    a = h.imu_since('Go2', t_imu)
    if a['dropped']: print('lost', a['dropped'], 'IMU samples')
    if a['count']: t_imu = int(a['t'][-1]); gyro = ned_to_zup(a['data'][:, 0:3]); acc = ned_to_zup(a['data'][:, 3:6])
    p = h.pose_since('Go2', t_pose)
    if p['count']: t_pose = int(p['t'][-1]); xyz = ned_to_zup(p['data'][:, 0:3]); wxyz = quat_ned_to_zup(p['data'][:, 3:7])
    for s in h.lidar_since('Go2', t_scan)['scans']:
        t_scan = s['t']; points = ned_to_zup(s['xyz'])   # sensor frame, z up
    clock = h.time_ns()                            # publish /clock from this
    time.sleep(0.01)
```
Any msgpack-rpc client works (C++: rpclib; receive bin as std::vector<char>).

## Motion limits for a planner (measured in the simulator, 6 tries each)
| | Go2 | Husky |
|---|---|---|
| forward | tracked at 89-92 % for 0.5-1.0 m/s; saturates near 1.1-1.2; below 0.3 only 55 % | 97 % up to 1.0 m/s (limit) |
| backward | 61-70 % | not measured |
| sideways | weak: 0.3 -> 0.12-0.18, 0.5 -> 0.33, 0.8 -> 0.51 m/s | none |
| yaw rate | 100 % up to 1.0, 98 % at 1.5 rad/s; 2.0 -> 1.33 | 98-100 % up to 1.0, 1.5 -> 1.36, 2.0 -> 1.89 rad/s |
| step up, all tries passed | 17 cm (end of the scan) | 7 cm (12 cm: 2 of 6) |
| narrow kerb crossed, all tries passed | 16 cm | 6 cm |
| step down | 20 cm (end of the scan) | 20 cm (end of the scan) |
| slope up, all tries passed | 15 deg (18 deg: one fall in 6) | 28 deg (30 deg: stalls) |
| zero command, 60 s, flat, after walking | 0.1 mm, yaw 0.0005 deg; roll and pitch were not measured here | - |
| zero command on a 10 deg slope, 20 s | 9 mm | creeps 65 mm |

The Husky moves forward about 0.09 m/s while turning in place at 0.6 rad/s (its mass is off-centre in the Clearpath model).
