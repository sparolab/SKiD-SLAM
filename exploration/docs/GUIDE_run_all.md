# Run the scenes: campus, mine, indoor, tunnel

[← exploration README](../README.md)

**One command, the scene is its last word.** From the cloned folder on the host (it builds the image first when it is missing):

```bash
bash docker/run.sh campus          # or: mine, indoor, tunnel, town, city
```

or in the container's shell:

```bash
roslaunch skid_slam run.launch mode:=exploration config:=campus      # or: mine, indoor, tunnel
```

A setting for one run goes in front, for example the earlier matcher: `SKID_MATCHER=inlier SKID_INTRA_DESCRIPTOR=inlier bash docker/run.sh campus` (it is printed and passed into
the container).

Before the first run do steps 1 and 2 below. You need Linux, Docker with BuildKit (`docker buildx`) and one folder for extra files. A GPU is needed for town and city only. Memory: 24 GB free, a run uses up to 22 GB. Disk: keep 80 GB free for
the build. The image is 17 GB unpacked (newer Docker versions keep the packed 6 GB as well and show 23 GB), the build cache 42 GB (a later build took 12.5 min with it; `docker builder prune`
gives it back), the extra files 0.3 GB, a run of 1000 s up to 2 GB.

| Scene | Needs besides this repository | Can you start it? |
|---|---|---|
| campus | the ANYmal D's files, one command | yes |
| mine | the ANYmal D's files and the mine's model files, one command each | yes |
| indoor, tunnel | the ANYmal D's files, one command | yes; **start checked, full run not yet verified** |
| town, city | the HERCULES simulator: a GPU, an own Epic account for its image, and its build, once | yes |

robot2 is an ANYmal D in the Gazebo scenes. Its model and policy are not in this repository or the image (no licence is stated for the policy); step 2 fetches them. Without them a run
stops before it starts and names the command. The ANYmal C of earlier versions is used only when you ask for it (`SKID_R2_ROBOT=anymal_c`), and [it does not start reliably](KNOWN_ISSUES.md).

## 1. Get and build (once, 1 to 1.5 hours)

```bash
git clone -b skid-pp-refactoring https://github.com/sparolab/SKiD-SLAM.git && cd SKiD-SLAM
# results go to the first folder, extra files to the second; in ~/.bashrc, so that every new terminal knows them
echo 'export SKID_OUTPUTS=$HOME/skid_outputs SKID_ASSETS_DIR=$HOME/skid_assets' >> ~/.bashrc && source ~/.bashrc
bash docker/run.sh --exploration            # builds the image (17 GB), starts the container, opens a shell in it
```

These steps were repeated on 2026-12-27 on a second machine, from a fresh clone of `skid-slam-pp` with an empty build cache, up to a started campus run; not yet on this branch.

Submodules need no command of yours, the build fetches them. After a `git pull` the image is still the old one: `docker rm -f skid-exploration-${SKID_USER:-$(id -u)}`, then
`bash docker/run.sh --exploration --rebuild` (`docker/run.sh` says so when the two differ). Containers and the results volume of the versions before 27 December 2026 are called `skid-exploration` and
`skid-exploration-outputs`, without a number.

All commands below are typed in that shell, in `/opt/skid-slam`. Another shell: `docker exec -it skid-exploration-${SKID_USER:-$(id -u)} bash`.

## 2. Extra files (once)

```bash
bash exploration/scripts/setup/fetch_assets.sh anymal_d   # every Gazebo scene: the ANYmal D's model and policy, builds its controller (2 minutes)
bash exploration/scripts/setup/fetch_assets.sh mine       # mine only: 110 MB
bash exploration/scripts/setup/fetch_assets.sh check      # says for every scene what is there and what is missing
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

`stop` is the length in simulated seconds. The simulation runs at most at 0.2 x real time and reached 0.10 to 0.12 in the last three runs of 1000 s, so that length takes about 2 to 3 hours. Give no other settings: the
profile has them all. Before it starts, the command checks disk, memory and files, and names what is missing.
From the host: `bash docker/run.sh campus stop:=1000` (or `mine`, `indoor`, `tunnel`). One run at a time. Ctrl-C ends a run early.

## 4. Check the start (after about 5 minutes)

```bash
bash exploration/scripts/run/check_start.sh
```

It asks the running programs, compares the settings of the run (`scene_profile_env.txt`) as well, and prints one line per point: `ok` or `FAIL`. It also says which ANYmal is running.
A setting of the lists in `scripts/run/start_check/` that you changed for this run is a FAIL there, unless you name it (one that is in neither list is compared only when you name it), one `--require` for each: `bash exploration/scripts/run/check_start.sh --require SKID_RSSI_ADAPTIVE=on`. Of `SKID_RSSI_ADAPTIVE` and `SKID_MEET_DIRECT_RETRY_S`
only the settings of the run are compared; that the planners have the first one shows in the block `step.adaptive` of `robot<n>_rssi_inlet.jsonl`.
It compares robots 1 to 3; a fourth robot is not compared. For town and city, on the host while the run is going (name of their container: [several people](#several-people-on-one-machine)):

```bash
docker exec skid-hercules-${SKID_USER:-$(id -u)} bash /opt/skid-slam/exploration/scripts/run/check_start.sh
```

The lists for town and city were checked against what their start scripts hand to the nodes, not yet beside a running simulator.

## 5. Results

Each run writes `$SKID_OUTPUTS/anchor_run_XXXXXX/` (town and city: `hercules_run_XXXXXX/`): `exit_reason.txt` (why it ended), `coop_cbba_robot<n>.jsonl` (regions and auctions), `skid_merge/` (map
fusion), `gt_lio_diag.jsonl` (true and estimated poses) and, in the Gazebo scenes, `skid.rrd` (open it with Rerun 0.46: `rerun skid.rrd`). The main files: [outputs guide](GUIDE_outputs.md).

## HERCULES

town and city run in the HERCULES simulator, which has an image of its own. On the host, one command starts the simulator and the stack, waits for both, and ends
both when the run is over or at Ctrl-C:

```bash
bash docker/run.sh town        # or: city
```

It first checks what it needs and names everything that is missing; nothing is started before that. The scene's file `configs/town.env` / `configs/city.env` holds the
map, the noise preset, the seed, the length and the speed. `stop:=<simulated s>` and `seed:=<n>` replace two of them, in every scene.

What it needs once: see [the simulator's page](../envs/hercules/sim/README.md). You need an NVIDIA GPU and an own Epic account for the Unreal image; the Go2's walking policy is
fetched from its origin. An Unreal image that is on the machine already is used without a pull, but every user needs an Epic licence of their own, accepted with their own account. Clone and
build on a disk that is not mounted `noexec` (`findmnt -T .` shows it), or set `HERC_HOME` to a folder on another disk; results may go anywhere.

**One simulator at a time per machine**, whoever started it: its ports are fixed (41451-41453 and 12400). When one runs already, the checks say `port 41451 41452 41453 in use`, and the
command ends; nothing is started or stopped. Wait until that run is over.

More: [several people on one machine](#several-people-on-one-machine).

**Speed.** The simulator does not wait for the stack. The scenes run at 0.15 x real time, so 1000 s take about 1.9 hours. A slower or faster machine:
`HERCULES_MAX_RTF=0.1 bash docker/run.sh town`. At the end the command says `THIS MACHINE WAS TOO SLOW` when the stack was 0.5 s (simulated) or more behind the
simulator. Do not use such a run; repeat it at a lower speed. While it runs, the largest delay so far is in `launch.log`: `largest delay behind the simulator`.

**Ending a run early:** Ctrl-C once, then wait up to 2 minutes: the stack writes its last files, then the simulator ends, and the command returns 130. A closed terminal ends the run in the same way. If only
the display of the stack's output is lost, the command says so and the run goes on.

### On a shared server, from the clone to a run

For a server without a display that you reach with ssh and share with others. Every step is typed on the server's host, not in a container.

```bash
tmux new -s hercules                      # a closed terminal ends the run; in tmux it goes on. Leave: Ctrl-b d, come back: tmux attach -t hercules
export SKID_USER=<your name>              # in every terminal, when several people use one account
export SKID_IMAGE=skid-slam:$SKID_USER    # an image of your own, so that your version does not replace that of somebody else
export SKID_OUTPUTS=<a folder for results>   # it may lie on a data disk
findmnt -T .                              # must not say noexec: clone on another disk then

git clone -b skid-pp-refactoring https://github.com/sparolab/SKiD-SLAM.git skid-slam-$SKID_USER && cd skid-slam-$SKID_USER
docker image inspect ghcr.io/epicgames/unreal-engine:dev-slim-5.2.1 > /dev/null && echo "the Unreal image is here"   # else: step 1 and 2 of the simulator's page
(cd exploration/envs/hercules/sim && ./build.sh)          # the simulator, once: about 20 minutes, 4 GB
bash docker/run.sh --exploration --build-only             # our image, once: 1 to 1.5 hours the first time, 80 GB free

bash exploration/scripts/run/hercules_host.sh town --check   # names everything that is missing, starts nothing
bash docker/run.sh town stop:=60                          # a short start first: about 10 minutes
bash docker/run.sh town                                   # 1000 s simulated: about 2 hours. The other scene: city
```

- **Which version:** commit `c9872c1` or later of this branch (28 December 2026, the exploration joined with the ground robots' look at their live scan). `git merge-base --is-ancestor c9872c1 HEAD && echo ok`
  says `ok` when your clone has it. An image built from an older commit does not have it and must be built again (last point); `docker image inspect -f '{{index .Config.Labels "skid.commit"}}' $SKID_IMAGE` names its commit.
- **Your own Epic licence** comes first, also when the Unreal image is on the server already ([the simulator's page](../envs/hercules/sim/README.md), step 1).
- **Is a simulator running already?** `ss -ltn | grep -E ':(4145[123]|12400) '` prints nothing when the ports are free. One simulator runs per machine; agree on times with the others.
- **Which GPU:** the simulator checks the first one; `export HERC_GPU=1` takes the second (numbers as in `nvidia-smi`). It uses no GPU memory.
- **How far is it?** The run prints its folder (`Run: ...`); `launch.log` in it goes on growing, and `fleet4_watch.csv` gets a line about every 20 seconds, with the simulated time in its second column.
- **Watching:** nothing opens a window. The results are files; look at them on your own computer ([outputs guide](GUIDE_outputs.md)).
- **Stop:** `tmux attach -t hercules`, Ctrl-C once, then wait up to 2 minutes.
- **After a `git pull`:** `bash docker/run.sh --exploration --rebuild --build-only`, with the same `SKID_IMAGE`; the simulator is built again only when files below `exploration/envs/hercules/sim` changed.

**Inside the container** the campus's line works too, `roslaunch skid_slam run.launch mode:=exploration config:=town`, but only while a simulator runs; else it names the
command above.

Without the simulator you can start the whole stack against a stand-in (robots follow their commands, rays are cast against the map, no physics), in the container:

```bash
M=/opt/skid-slam/exploration/envs/hercules/ros1
python3 $M/test/stand_in_simulator.py --map $M/maps/town.json --port 41461 --rtf 0.2 --drone-channels 70 &
HERCULES_PORT=41461 roslaunch skid_slam run.launch mode:=exploration config:=town stop:=60
```

## Several people on one machine

Containers, the results volume and the simulator's results carry your user number in their names, so people with accounts of their own do not meet. A container that belongs to somebody else is
refused, not entered or removed. The image is the exception: it writes with the number of the user who built it, so each account builds its own, in full, under its own name:
`export SKID_IMAGE=skid-slam:exploration-$USER`.

**One account for several people:** the number is the same for all, so each person first types, in every terminal,

```bash
export SKID_USER=<your name>
```

and nothing else: containers, the volume and the simulator's results are then separate, and the image can be shared. A `--rebuild`
replaces the shared image for everybody; `export SKID_IMAGE=skid-slam:<your name>` gives you one of your own. Do not write `SKID_OUTPUTS` into the common `~/.bashrc` (step 1); without it
your results go to the volume `skid-exploration-outputs-<your name>`, or give a folder of your own in your terminal.

Two simulations at the same time on one machine slow each other down, each takes most of the processors: agree on times with the others.
One HERCULES simulator runs per machine, and every person needs an Epic licence of their own ([HERCULES](#hercules)).

## If something is missing

| Message | What to do |
|---|---|
| `MISSING ...` | the line says which command gets it |
| `no HERCULES simulator answers` | type the command it names, on the host |
| `THIS MACHINE WAS TOO SLOW` | lower `HERCULES_MAX_RTF` ([HERCULES](#hercules)) and repeat the run |
| `MISSING the ANYmal D of robot2` | `bash exploration/scripts/setup/fetch_assets.sh anymal_d` in the container, once (step 2) |
| `SKID_R2_ROBOT=anymal_d: missing ...` | you asked for the D without its files: step 2 |
| `... is not a writable folder` | the container was started without `SKID_ASSETS_DIR`: `docker rm -f skid-exploration-${SKID_USER:-$(id -u)}`, then step 1's last line again, in a terminal where `echo $SKID_ASSETS_DIR` prints the folder |

Other settings (matcher, robots, start poses): [configuration guide](GUIDE_config.md). Known problems: [known issues](KNOWN_ISSUES.md).
