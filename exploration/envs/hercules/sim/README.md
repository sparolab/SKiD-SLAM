# The simulator: HERCULES with a Husky, a Go2 and a drone in lockstep

[HERCULES](https://github.com/lunarlab-gatech/HERCULES) (Unreal Engine 5.2.1, AirSim) with our patches: one clock for all robots, buffered IMU, pose and LiDAR, a map from a JSON file,
Husky and Go2 in MuJoCo. Headless. This folder has our code, patches and scripts; everything else is fetched at pinned versions ([LICENSES.md](LICENSES.md)). Calls and data: [INTERFACE.md](INTERFACE.md).

**State (2026-12-27): built from a clean copy of this folder with `build.sh`; the plugin library is bit-identical to the one of our experiments, and all of `checks/run_checks.sh` passed. With the final scripts the build ran in folders of user id 1001; the build for id 1000 ran just before the last change of `build_in_container.sh`, which only concerns other ids. One machine; step 1 below (Epic licence, login, pull) was not part of that test.**

**Needs.** x86-64 Linux with Docker, the NVIDIA driver and container toolkit, git, curl, python3, ss. Tested machine: Core i9-10900X, RTX 3090, driver 580.196.07, Ubuntu 24.04, 188 GB RAM; the container
had 8 cores and 48 GB. Disk: image 45.6 GB, fetched sources 2.3 GB (14 min on our line), whole build folder 4.0 GB; it must be on a disk that is not mounted `noexec`. RAM: build up to 5.5 GB, simulator up to 3.5 GB with the default LiDARs (peaks of the container, with file cache; smaller machines not tried). The simulator uses no GPU memory (`-nullrhi`), but
the GPU and driver are still checked. Time: fetch 6 to 14 min, build 8 min (8 jobs on 10 threads of that processor, beside another build).

## From nothing to a running simulator

1. **Epic licence. Each user does this alone, with their own accounts:** link your GitHub account to an Epic Games account (epicgames.com, Account, Apps and Accounts), accept the Unreal Engine licence and the
   invitation to the EpicGames organisation on GitHub, make a GitHub token with `read:packages`. The image and what you build with it are under Epic's licence: do not pass them on.
2. In a terminal:
```bash
docker login ghcr.io                                                   # GitHub user name, the token as password
docker pull ghcr.io/epicgames/unreal-engine:dev-slim-5.2.1
git clone https://github.com/sparolab/SKiD-SLAM.git && cd SKiD-SLAM/exploration/envs/hercules/sim    # on the branch that has this folder
./build.sh                                                             # fetch, patch, build, offline checks; log in _sim/build.log
./launch.sh --version
./launch.sh --check --map maps/test_map.json                           # only the checks, starts nothing
./launch.sh --map maps/test_map.json --out runs/first                  # runs until Ctrl-C; runs/first/READY appears when the clock runs
```
3. `build.sh` ends with "offline checks: 21 PASS, 1 FAIL" (in two lines). That is expected: the one FAIL is the known line D4, explained in [checks/EXPECTED.md](checks/EXPECTED.md); any other FAIL is not. Does it work? `checks/run_checks.sh` prints PASS or FAIL per check; expected figures: [checks/EXPECTED.md](checks/EXPECTED.md). Do not use the simulator meanwhile.
4. Stop: Ctrl-C, or `kill -TERM` to `launch.sh` (a script that starts it with `&` must use TERM; bash ignores Ctrl-C there). Remove everything: delete `_sim/` and `runs/`, `docker rmi` the image. If your user id is not 1000, `_sim/` holds files of the image's user:
   `docker run --rm --user root --entrypoint rm -v "$PWD":/x ghcr.io/epicgames/unreal-engine:dev-slim-5.2.1 -rf /x/_sim`.

A run like our experiments (scenes `town` and `city`; their maps and noise preset belong to the SLAM side, not to this folder):
```bash
./launch.sh --map town.json --out runs/town1 --noise-preset noise.json --seed 1 --robot-bodies --max-rtf 0.15 --scan-buffer-s 30 \
  --lidar-drone channels=70,elev_min_deg=-52.38461538,elev_max_deg=52
```

## Interface of launch.sh

One command on the host, in the foreground. **Options:** `--check`, `--version`, `--map FILE` (without: flat ground), `--out FOLDER` (under `HERC_OUT` or `HERC_HOME`), `--noise-preset FILE or name in hardening/presets`,
`--seed`, `--robot-bodies`, `--max-rtf` (0: as fast as possible), `--scan-buffer-s`, `--lidar-husky/-go2/-drone k=v,...`, `--ready-timeout` (240 s) and more: `--help`. **Variables (default):** `HERC_HOME` (`_sim`),
`HERC_OUT` (`runs`), `HERC_CONTAINER` (`hercules-sim`), `HERC_IMAGE` (the image above), `HERC_GPU` (0), `HERC_CPUS` (8, whole number), `HERC_MEM` (48g), `HERC_MIN_FREE_GB` (5). If the container does not exist it is made and
removed at the end; if it is stopped it is started and stopped; if it runs it stays. **Exit codes:** 0 stopped on request; 2 wrong option, file not readable, or a simulator already runs in the container; 10 Unreal, 11 Go2, 12 Husky ended by itself; 13 not
ready in time; checks: 20 image, 21 build, 22 GPU or driver, 23 disk, 24 map or preset, 25 port, 26 docker or container. **Files in the run folder:** `READY` (only while the clock runs), `hub.json` (the whole configuration),
`map.json`, `noise_preset.json`, `settings.json`, `robot_distances.json/.csv`, `imu_true_bias_{Husky1,Go2,Drone1}.csv` (with IMU noise), `unreal.log`, `go2.log`, `husky.log`, `mj_*.npz`, `pids.json`.
**Ports:** 41451 drone, 41452 Husky, 41453 Go2 on 127.0.0.1; `HERC_BIND=0.0.0.0` opens them to other machines (there is no password, so use a firewall). 12400 internal, always 127.0.0.1.

## Known limits

- One simulator at a time on a machine. Real-time factor on the tested machine 1.6 (50 boxes) to 1.1 (2122 objects), without SLAM beside it.
- **Robots do not collide with each other** and pass through; look at `robot_distances.json` after every run. Without `--robot-bodies` only the drone is visible to other robots' LiDARs.
- Each scan is taken from one pose: no motion distortion, so do not deskew. No intensity, no dropouts. IMU and range noise only with a preset or the noise options.
- Go2 sideways 0.12-0.51 m/s for 0.3-0.8 commanded, falls appear from 18 degrees slope; Husky climbs 7 cm steps and moves forward about 0.09 m/s while turning in place. Friction, tyre contact and track width of the Husky are model choices.
- Not tested: rendering (cameras) with this version, a C++ client, a second machine. For users whose id is not 1000, build and start were tested in folders of another id, not from a second account.
