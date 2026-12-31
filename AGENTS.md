# Setup guide for coding agents

You are setting up and running this repository for a user. It has two parts:

- **SKiD-SLAM (mapping)**: multi-robot LiDAR SLAM on a recorded bag. Steps 1 to 6 take the user from a fresh machine to a live RViz view of the robots merging their maps, and to a picture of the result.
- **SKiD-SLAM++ (exploration)**: three robots explore a simulated scene. It needs no data. Step 7.

Follow the steps in order. Run every command yourself, check its output before you go on, and stop to ask the user only where a step says **Ask**. `./skid help` lists the commands of the repository, `./skid help COMMAND` explains one, and `--dry-run` behind `setup`, `run` or `shell` prints the Docker commands without running them.

## 0. Ask the user first

**Ask**, in a single message:

1. **Mapping or exploration?** For the exploration go to step 1 and 2, then to step 7.
2. ROS version for the mapping: **ROS 1 (Noetic)** or **ROS 2 (Humble)**.
3. Build method: **Docker** (recommended; any Linux host with Docker) or **from source** (Noetic on Ubuntu 20.04, or Humble on Ubuntu 22.04).
4. Dataset: where their copy of `majang.bag` (about 23 GB) or `planetary_analog.bag` is. The datasets are not available for download from this repository. If the user has no copy, offer the exploration, or a bag of their own; do not search the web for one.
5. Where to save results (default `~/skid_slam_results`).

## 1. Check the machine

- Docker: `docker info` must answer without `sudo`; `./skid` does not use `sudo`. If it does not, tell the user to start the service or to join the group `docker`.
- From source: `ls /opt/ros` must show `noetic` or `humble`.
- Free disk space, with `df -h`. Mapping: the bag, about 25 GB more on ROS 2 (the converted bag), and about 10 GB for images and builds. Exploration: 80 GB.

## 2. Get the code

`./skid` and the exploration are on the branch `skid-pp-refactoring`, not on `main`.

```bash
git clone -b skid-pp-refactoring https://github.com/sparolab/SKiD-SLAM.git
cd SKiD-SLAM
```

`./skid setup` fetches the submodules that it needs. Only for a build from source, type `git submodule update --init`, without `--recursive`, and check that `thirdparty/SOLiD`, `thirdparty/KISS-Matcher` and `thirdparty/small_gicp` are not empty. The submodules in `exploration/thirdparty/` and `thirdparty/KISS-IMU` stay empty; the mapping does not need them.

## 3. Build the mapping

### Docker

```bash
./skid setup mapping          # ROS 1: image skid-slam:noetic
./skid setup mapping-ros2     # ROS 2: image skid-slam:humble
```

The build needs internet access and takes about 10 to 20 minutes. It ends with a line that begins with `Ready.`

### From source, ROS 1 (Noetic)

```bash
sudo add-apt-repository -y ppa:borglab/gtsam-release-4.0
sudo apt install -y libgtsam-dev libgtsam-unstable-dev libflann-dev liblz4-dev libtbb-dev
mkdir -p ~/catkin_ws/src && ln -s "$PWD" ~/catkin_ws/src/SKiD-SLAM
cd ~/catkin_ws && source /opt/ros/noetic/setup.bash && catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

### From source, ROS 2 (Humble)

```bash
sudo apt install -y ros-humble-gtsam libflann-dev liblz4-dev libtbb-dev
mkdir -p ~/ros2_ws/src && ln -s "$PWD" ~/ros2_ws/src/SKiD-SLAM
cd ~/ros2_ws && source /opt/ros/humble/setup.bash
colcon build --base-paths src/SKiD-SLAM/ros2 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

`--base-paths .../ros2` is required. Without it, colcon also finds the ROS 1 package.

The build makes the executables `skid_slam_imageProjection`, `skid_slam_featureExtraction`, `skid_slam_imuPreintegration`, `skid_slam_mapOptmization` and `skid_slam_mapFusion`, on ROS 2 also `skid_slam_fastlioKeyframes`.

## 4. Prepare the data

- ROS 1: use the `.bag` file as it is.
- ROS 2: the bags are ROS 1 bags. Convert them once (`pip install rosbags`):

  ```bash
  rosbags-convert --src majang.bag --dst majang --dst-typestore ros2_humble --dst-version 5
  ```

## 5. Run the mapping

Take the config that matches the bag: `majang` or `planetary_analog`. Keep RViz on, so that the user can watch; add `rviz:=false` only when there is no display.

**To look at it only**, one command starts the nodes and plays the bag. Its container is removed at the end, so nothing is saved:

```bash
xhost +local:docker
./skid run majang --bag /path/to/majang.bag            # ROS 2: --bag /path/to/majang --ros2
```

**To keep the results**, run the launch in a container with a name and folders for bags and results, and play the bag through `docker exec`. ROS 1:

```bash
mkdir -p $HOME/skid_slam_results
docker run -d --name skid --net=host -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /path/to/bags:/data:ro -v $HOME/skid_slam_results:/results skid-slam:noetic \
  bash -c "source /catkin_ws/devel/setup.bash && exec roslaunch skid_slam run.launch config:=majang \
           save_poses:=true save_map:=true save_whole_map:=true save_dir:=/results"
docker exec skid bash -c "source /catkin_ws/devel/setup.bash && rosbag play --clock /data/majang.bag"
docker kill --signal=SIGINT skid && docker wait skid   # as Ctrl-C: results are saved before it exits
docker rm skid
```

ROS 2: the same with the image `skid-slam:humble`, `source /ros2_ws/install/setup.bash`, `exec ros2 launch skid_slam run.launch.py ...` and `ros2 bag play /data/majang --clock`.

From source: start `roslaunch skid_slam run.launch ...` or `ros2 launch skid_slam run.launch.py ...` with the same arguments, play the bag from a second shell, then stop the launch with **Ctrl-C** (SIGINT) and wait. Writing the results can take a minute.

In RViz each robot has its own colour. The robots first map in their own frames; when loops between robots are verified, their maps move into one frame.

## 6. Verify and report

- The logs contain `loop jackalX <-> jackalY verified` and `PCM: N / M loops ... are consistent`: loops between robots were found and accepted. Read them (`docker logs skid`) before `docker rm`.
- `<save_dir>/<robot>/` exists for every robot and contains `<robot>_global_path.txt` (TUM format), `<robot>_global_map.pcd` and `<robot>_whole_map.pcd`.
- Show the result. Render the merged maps and trajectories from above, save the picture as `fused_map.png`, and open it for the user (`RESULTS_DIR` is the folder of results):

  ```python
  import glob, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
  def read_pcd(path):  # binary PCD with float32 x y z ...
      with open(path, "rb") as f:
          header = {}
          while True:
              key, *val = f.readline().decode().split()
              header[key] = val
              if key == "DATA": break
          n, fields = int(header["POINTS"][0]), header["FIELDS"]
          data = np.frombuffer(f.read(), dtype=np.float32, count=n * len(fields)).reshape(n, len(fields))
      return data[:, :2]
  results = "RESULTS_DIR"
  colors = ["#5C6BC0", "#EC407A", "#26A69A"]
  robots = sorted(d.rstrip("/").split("/")[-1] for d in glob.glob(f"{results}/*/"))
  pts = [read_pcd(f"{results}/{r}/{r}_whole_map.pcd")[::5] for r in robots]
  xy = np.concatenate(pts); col = np.concatenate([[colors[i]] * len(p) for i, p in enumerate(pts)])
  order = np.random.default_rng(0).permutation(len(xy))  # mix robots so none hides the others
  fig, ax = plt.subplots(figsize=(10, 10))
  ax.scatter(xy[order, 0], xy[order, 1], s=0.15, c=col[order], alpha=0.4, linewidths=0)
  for i, r in enumerate(robots):
      path = np.loadtxt(f"{results}/{r}/{r}_global_path.txt")
      ax.plot(path[:, 1], path[:, 2], c=colors[i], lw=2, label=r)
  lo, hi = np.percentile(xy, [1, 99], axis=0); pad = 0.05 * (hi - lo).max()
  ax.set_xlim(lo[0] - pad, hi[0] + pad); ax.set_ylim(lo[1] - pad, hi[1] + pad)
  ax.set_aspect("equal"); ax.legend(loc="upper right"); ax.axis("off")
  fig.savefig(f"{results}/fused_map.png", dpi=150, bbox_inches="tight")
  ```

- Report to the user: the number of verified loops per robot pair, the number of keyframes per robot (lines in each path file), the output folder, and `fused_map.png`. The maps of different robots should overlap where they shared the environment.

## 7. Exploration

**Ask** before you start: the first build takes 1 to 1.5 hours and 80 GB of free disk, and a complete run of 1000 simulated seconds takes two to three hours. Tell the user that `./skid setup` downloads a walking policy for the ANYmal D whose licence is not stated: for their own use, not to be passed on.

```bash
./skid doctor                    # one line for each thing; MISSING names the command that brings it
./skid setup campus              # image and files, once
./skid run campus --stop 300     # a first, shorter run
./skid check                     # in a second shell, about 5 minutes after the start: must end with START OK
./skid eval                      # after the run: the judgement
```

- The run prints its folder, below `~/skid_slam_data/outputs` (`SKID_OUTPUTS` sets another one). `exit_reason.txt` in it says why the run ended.
- `./skid eval` counts a run as whole from 1000 s on. After a shorter one it leaves lines "not shown" and exits with 2; that is not an error.
- Stop a run with Ctrl-C (SIGINT) and wait for its end. One run at a time on a machine.
- Report the lines of `./skid eval` as they are. Do not change a setting or a limit to turn a "NO" into a "yes".
- Start with `campus`. `indoor` and `tunnel` have never finished a complete run, and the ANYmal's position can jump there: do not use them for comparisons. `town` and `city` need an NVIDIA GPU and the user's own Epic Games account; the user does the licence step ([how](exploration/envs/hercules/sim/README.md)).

More: [run guide](exploration/docs/GUIDE_run_all.md), [known issues](exploration/docs/KNOWN_ISSUES.md).

## 8. Troubleshooting

| Symptom | Fix |
| --- | --- |
| A line that begins with `skid:` or `MISSING` | It names what is missing and the command that brings it |
| CMake: `thirdparty/... is empty` | `git submodule update --init` |
| colcon: duplicate package `skid_slam` or a catkin error | Build with `--base-paths <repo>/ros2` |
| Mapping nodes start but nothing happens | Play the bag with `--clock`; the topics are `/<robot>/<pointCloudTopic>` and `/<robot>/<imuTopic>` from the config |
| Robots never align | Look for `verified` in the logs. If there is none, see the tuning tips in `ros1/config/GUIDE.md` |
| A changed parameter file has no effect in Docker | The image holds a copy: `./skid setup mapping --rebuild` (or `mapping-ros2`) |
| No results written | Stop the launch with Ctrl-C or SIGINT and wait. `ros2 launch` exits on SIGTERM without stopping its nodes cleanly, so do not use `docker stop`, `kill` or `timeout` |

Arguments and outputs: `ros1/launch/GUIDE.md`, `ros2/launch/GUIDE.md`. Parameters: `ros1/config/GUIDE.md`, `ros2/config/GUIDE.md`. To change the code: `CONTRIBUTING.md`.
