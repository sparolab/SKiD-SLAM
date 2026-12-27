# Run the scenes: campus, mine, indoor, tunnel

[← exploration README](../README.md)

**One command, the scene is its last word.** From the cloned folder on the host (it builds the image first when it is missing):

```bash
bash docker/run.sh campus          # or: mine, indoor, tunnel
```

or in the container's shell:

```bash
roslaunch skid_slam run.launch mode:=exploration config:=campus      # or: mine, indoor, tunnel
```

A setting for one run goes in front, for example the earlier matcher: `SKID_MATCHER=inlier SKID_INTRA_DESCRIPTOR=inlier bash docker/run.sh campus` (it is printed and passed into
the container).

Before the first run do steps 1 and 2 below. You need Linux, Docker with BuildKit (`docker buildx`) and one folder for extra files. No GPU is needed. Memory: 24 GB free, a run uses up to 22 GB. Disk: keep 80 GB free for
the build. The image is 17 GB unpacked (newer Docker versions keep the packed 6 GB as well and show 23 GB), the build cache 42 GB (a later build took 12.5 min with it; `docker builder prune`
gives it back), the extra files 0.3 GB, a run of 1000 s up to 2 GB.

| Scene | Needs besides this repository | Can you start it? |
|---|---|---|
| campus | nothing; for the ANYmal D one command | yes |
| mine | the mine's model files, one command; for the ANYmal D one more | yes |
| indoor, tunnel | nothing; for the ANYmal D one command | yes; **start checked, full run not yet verified** |

robot2 is an ANYmal D in our runs. Its model and policy are fetched with one command. Without them robot2 is an ANYmal C and everything else is the same.

## 1. Get and build (once, 1 to 1.5 hours)

```bash
git clone -b skid-slam-pp https://github.com/sparolab/SKiD-SLAM.git && cd SKiD-SLAM
# results go to the first folder, extra files to the second; in ~/.bashrc, so that every new terminal knows them
echo 'export SKID_OUTPUTS=$HOME/skid_outputs SKID_ASSETS_DIR=$HOME/skid_assets' >> ~/.bashrc && source ~/.bashrc
bash docker/run.sh --exploration            # builds the image (17 GB), starts the container, opens a shell in it
```

These steps were repeated on 2026-12-27 on a second machine, from a fresh clone with an empty build cache, up to a started campus run.

Submodules need no command of yours, the build fetches them. After a `git pull` the image is still the old one: `docker rm -f skid-exploration`, then
`bash docker/run.sh --exploration --rebuild` (`docker/run.sh` says so when the two differ).

All commands below are typed in that shell, in `/opt/skid-slam`. Another shell: `docker exec -it skid-exploration bash`.

## 2. Extra files (once)

```bash
bash exploration/scripts/fetch_assets.sh mine       # mine: 110 MB
bash exploration/scripts/fetch_assets.sh anymal_d   # ANYmal D: downloads the model and the policy, builds the controller
bash exploration/scripts/fetch_assets.sh check      # says for every scene what is there and what is missing
```

`SKID_ASSETS_DIR` must not lie on a disk mounted `noexec` (often a separate data disk; `findmnt -T <folder>` shows it): the ANYmal D's controller is built and started there.
The scripts say so. `SKID_OUTPUTS` may lie on such a disk.

The script downloads each file from its original address, at a fixed version, and checks its sha256 ([list](../configs/assets.txt)). The policy has no stated licence:
do not pass it on. A run that lacks a file stops and names it.

The odometry needs nothing from you: FAST-LIO, BIEVR-LIO and KISS-IMU (the drone's, public, [sparolab/KISS-IMU](https://github.com/sparolab/KISS-IMU)) are in the image. Without KISS-IMU the drone has no
odometry and the run stops at once with one line that says how to get it.

## 3. Run (one command each)

```bash
roslaunch skid_slam run.launch mode:=exploration config:=campus stop:=1000
roslaunch skid_slam run.launch mode:=exploration config:=mine stop:=1000
roslaunch skid_slam run.launch mode:=exploration config:=indoor stop:=1000   # start checked, full run not yet verified
roslaunch skid_slam run.launch mode:=exploration config:=tunnel stop:=1000   # start checked, full run not yet verified
```

`stop` is the length in simulated seconds. The simulation runs at most at 0.2 x real time, so 1000 s take about 1.5 to 2 hours. Give no other settings: the
profile has them all. Before it starts, the command checks disk, memory and files, and names what is missing.
From the host: `bash docker/run.sh campus stop:=1000` (or `mine`, `indoor`, `tunnel`). One run at a time. Ctrl-C ends a run early.

Somebody else uses this machine too: take names and folders of your own in every shell, `export SKID_CONTAINER=skid-<your name> SKID_IMAGE=skid-slam:exploration-<your name>`
and your own `SKID_OUTPUTS` and `SKID_ASSETS_DIR`. Write your own name, not `$USER`: when several people share one account it is the same for all of them. The ports do not clash (each container has its own); two runs at once share the processors and both get slower.

## 4. Check the start (after about 5 minutes)

```bash
bash exploration/scripts/check_start.sh
```

It asks the running programs, not the files, and prints one line per point: `ok` or `FAIL`. It also says which ANYmal is running.

## 5. Results

Each run writes `$SKID_OUTPUTS/anchor_run_XXXXXX/`: `exit_reason.txt` (why it ended), `coop_cbba_robot<n>.jsonl` (regions and auctions), `skid_merge/` (map
fusion), `gt_lio_diag.jsonl` (true and estimated poses) and `skid.rrd` (open it with Rerun 0.46: `rerun skid.rrd`). Every file: [outputs guide](GUIDE_outputs.md).

## If something is missing

| Message | What to do |
|---|---|
| `MISSING ...` | the line says which command gets it |
| `config:=town` or `city` stops at once | they need the HERCULES simulator, which is not in this version yet |
| `NOTICE: robot2 is the ANYmal C` | fine; for the D see step 2 |
| `SKID_R2_ROBOT=anymal_d: missing ...` | you asked for the D without its files: step 2, or leave the setting out |
| `... is not a writable folder` | the container was started without `SKID_ASSETS_DIR`: `docker rm -f skid-exploration`, then step 1's last line again, in a terminal where `echo $SKID_ASSETS_DIR` prints the folder |

## Comes next: town and city

`town` and `city` run on the HERCULES simulator, which is not in this version yet; the two names stop with a message. What is here already, and a start without the simulator:
[the HERCULES page](../envs/hercules/ros1/README.md).

Other settings (matcher, robots, start poses): [configuration guide](GUIDE_config.md). Known problems: [known issues](KNOWN_ISSUES.md).
