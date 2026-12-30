# What this folder changes in HERCULES

`build.sh` fetches HERCULES at a pinned commit (`env.sh`) and applies `patches/`. Without the settings or the start option for them the changes do nothing, except that AirSim's stepped clock counts whole nanoseconds.

**`patches/0001-gpu-lidar-options.patch`**: three options of AirSim's rendered GPU LiDAR (`GPULidarSimpleParams.hpp`, `LidarCamera.*`): capture only after the sensor has turned a given angle, skip the captures for
segmentation and intensity when they are not used, and read the depth image back without waiting for the render thread. `launch.sh` does not use this LiDAR; its scans are rays cast by the hub below.

**`patches/0002-lockstep-clock-and-hub.patch`**:

| part | change |
|---|---|
| clock | AirSim's clock and physics advance from the Unreal game thread by one fixed step per frame, not in a thread paced by wall time. With the hub the clock starts at exactly 1 s |
| `Hercules/HerculesHub.*` | links Unreal with the two MuJoCo processes, takes the commands, builds the map from the JSON file, casts the LiDAR rays and buffers IMU, poses and scans |
| `Hercules/HerculesBodies.h`, `HerculesNoise.h` | the robots' boxes and the distances between them; IMU and range noise |
| `RpcLibServerBase.cpp`, `HerculesHubApi.hpp` | the calls of [INTERFACE.md](INTERFACE.md) |
| `ComputerVisionPawnSimApi.*` | with the lockstep clock the second update in the same frame is skipped; it would write angular velocity 0 |

**Beside the plugin**, in `hardening/`: `launch_sim.py` starts Unreal and the two MuJoCo processes; `hercules_robot.py` and `mj_world.py` simulate Husky and Go2; `husky.xml` is the Husky's model; `hercules_client.py` is a small Python client.

**Reproducing the build.** The reference build's plugin library has the sha256 `3db71ae4...`. The compiler packages come from archives without fixed versions, so another build can differ; `checks/run_checks.sh` then decides whether it behaves the same.
