# Run the scenes, from a clean machine to a judged run

[← exploration README](../README.md)

Everything is typed on the host, in the cloned repository. In short:

```bash
./skid doctor            # what is there, what is missing, and the command that brings it
./skid setup campus      # once
./skid run campus        # 1000 simulated seconds, 2 to 3 hours
./skid check             # 5 minutes after the start, in a second terminal
./skid eval              # after the run
```

Begin with `campus`. `town` and `city` need a second simulator: [HERCULES](#hercules).

| Scene | Needs besides Docker | State |
|---|---|---|
| `campus` | the files of the ANYmal D; `./skid setup` fetches them | runs of 1000 s finished |
| `mine` | the same, and the map of the mine; `./skid setup` fetches both | runs of 1000 s finished |
| `indoor`, `tunnel` | the files of the ANYmal D | start checked, a full run is not verified; not for comparisons ([why](KNOWN_ISSUES.md#indoor-tunnel-the-anymals-position-jumps-during-its-turn-at-the-start)) |
| `town`, `city` | an NVIDIA GPU, an Epic account of your own, the HERCULES simulator | runs of 1000 s finished |

What a machine needs:

- Linux with Docker and BuildKit (`docker buildx`). No GPU for the Gazebo scenes. Your user must be allowed to use Docker, and must not be root.
- Memory: 24 GB available, a run uses up to 22 GB. The first run of a scene also converts its mesh for the viewer (about 3 minutes and 20 GB for the campus).
- Disk: 80 GB free while the image is built. The image is 17 GB unpacked, the build cache 42 GB. A run of 1000 s writes up to 2 GB.

## 1. Get and build (once)

```bash
git clone -b skid-pp-refactoring https://github.com/sparolab/SKiD-SLAM.git
cd SKiD-SLAM
./skid doctor
./skid setup campus
```

`setup` builds the image `skid-slam:exploration` from the checked-out commit, which takes 1 to 1.5 hours the first time, and then does step 2. It fetches the submodules itself.
What is there already is not built or downloaded again. `./skid setup campus --dry-run` only prints the commands.

Two folders on the host are used. Set them in `~/.bashrc` if the defaults do not suit you:

| Variable | Default | Holds |
|---|---|---|
| `SKID_OUTPUTS` | `~/skid_slam_data/outputs` | the run folders. A run asks for 5 GB of free space here, in town and city 10 GB |
| `SKID_ASSETS_DIR` | `~/skid_slam_data/assets` | the downloaded files of step 2, 0.3 GB |

They are mounted when your container is made. After a change of one of them remove the container ([below](#the-container)); the next command makes it again.

**After a `git pull`** the image is still the old one, and `./skid run` says so. Build it again with `./skid setup campus --rebuild` (about 12 minutes while the build cache is there), then remove your container.

More about the image and its options: [installation guide](GUIDE_install.md).

## 2. Extra files (once)

`./skid setup` fetches them for the scene that you name:

```bash
./skid setup campus      # also for indoor and tunnel: model, policy and controller of the ANYmal D (2 minutes)
./skid setup mine        # the same, and the map of the mine (110 MB)
```

They are not in the repository, because no licence is stated for the policy of the ANYmal D and the map is large. Each file comes from its original address, at a fixed version, and is checked against its sha256 ([list](../configs/assets.txt)).
Do not pass the policy on. A run that lacks a file stops before it starts and names it.

`SKID_ASSETS_DIR` must not lie on a disk mounted `noexec`, often a separate data disk (`findmnt -T <folder>` shows it): the controller of the ANYmal D is built and started there. `SKID_OUTPUTS` may lie on such a disk.

## 3. Run

```bash
./skid run campus --stop 300        # a short run first, at least 25 minutes
./skid run campus                   # 1000 simulated seconds
./skid run mine
./skid run indoor                   # start checked, a full run is not verified
./skid run tunnel                   # the same
```

`--stop` is the length in simulated seconds, `--seed` the seed of the simulator. Gazebo runs at most at 0.2 x real time and reached 0.10 to 0.12 in runs of 1000 s, so these take 2 to 3 hours.

A run needs no other setting. To change one, add it as `NAME=VALUE`; `./skid options` lists them, the [configuration guide](GUIDE_config.md) explains them:

```bash
./skid run campus SKID_MATCHER=inlier
```

Before it starts, the command checks disk, memory and files and names what is missing. Start one run at a time. Ctrl-C ends a run early; its files are kept. Nothing opens a window.
On a machine that you reach with ssh, start it inside `tmux`: a closed terminal ends the run.

## 4. Check the start

About five minutes after the start, in a second terminal:

```bash
./skid check
```

It asks the running nodes for their settings and prints `ok` or `FAIL` for each point. The last line is `START OK` when the run is the one that its scene describes. A setting that you changed on purpose counts as a FAIL unless you name it:

```bash
./skid check --require SKID_RSSI_ADAPTIVE=off
```

It looks at robots 1 to 3. The lists for town and city have not been tried beside a running simulator.

## 5. Judge and look at the results

```bash
./skid eval                         # the newest run
./skid eval anchor_run_XXXXXX       # this one
```

This prints 14 lines with yes, NO, not shown, by hand or not measured. Exit status 0 means that no line failed. What each line asks, with its limits: [judging a run](../evaluation/README.md).
A run shorter than 1000 s is judged too, but lines about the whole run are then "not shown".

Each run has a folder of its own in `SKID_OUTPUTS`: `anchor_run_XXXXXX`, in town and city `hercules_run_XXXXXX`. The first files to look at:

| File | |
|---|---|
| `exit_reason.txt` | why the run ended, and when |
| `launch.log` | the output of all nodes |
| `coop_cbba_robot<n>.jsonl` | regions, auctions, meetings |
| `skid_merge/` | map fusion |
| `gt_lio_diag.jsonl` | true and estimated poses |
| `skid.rrd` | the recording for the viewer (Gazebo scenes) |

How to open the recording, and every other file: [outputs guide](GUIDE_outputs.md).

## The container

The Gazebo scenes run in a container `skid-exploration-<user number>` that stays between runs. `./skid shell` opens a shell in it, in `/opt/skid-slam`; the `./skid` commands work there too, except `setup`.

Remove it when you are done, after a rebuild of the image, or after a change of the two folders. Results and downloaded files are on the host and stay:

```bash
docker rm -f skid-exploration-${SKID_USER:-$(id -u)}
```

## HERCULES

`town` and `city` run in the HERCULES simulator (Unreal Engine and MuJoCo). It has a container of its own; `./skid run` starts it, waits for it and ends it with the run.

**Once.** You need an NVIDIA GPU with its driver and the container toolkit, 45.6 GB of disk for the Unreal image and 15 GB for the simulator, and an Epic account.

1. Accept the licence of the Unreal Engine with your own Epic account, link it to your GitHub account and make a GitHub token: step 1 of [the simulator's page](../envs/hercules/sim/README.md). Every user does this, also when the image is on the machine already.
2. Get the image, unless it is there (`docker image inspect ghcr.io/epicgames/unreal-engine:dev-slim-5.2.1`):
   ```bash
   docker login ghcr.io        # GitHub user name, the token as password
   docker pull ghcr.io/epicgames/unreal-engine:dev-slim-5.2.1
   ```
3. Build the simulator (about 20 minutes, 4 GB) and, when it is missing, the exploration image:
   ```bash
   ./skid setup town           # city needs nothing more
   ```

The repository must not lie on a disk mounted `noexec` (`findmnt -T .` shows it), or set `HERC_HOME` to a folder on another disk.

**Run.**

```bash
./skid run town --dry-run      # names everything that is missing, starts nothing
./skid run town --stop 60      # a short start first, about 10 minutes
./skid run town                # 1000 simulated seconds, about 2 hours
./skid run city
```

`./skid check` and `./skid eval` work as in the Gazebo scenes. There is no recording for the viewer.

**One simulator per machine,** whoever started it, because its ports are fixed (41451 to 41453, and 12400). When one runs already, the command says that the ports are in use and ends; nothing is started or stopped.

**Speed.** The simulator does not wait for the robots' programs. The scenes run at 0.15 x real time. At the end the command says `THIS MACHINE WAS TOO SLOW` when the programs were 0.5 simulated seconds or more behind. Do not use such a run; repeat it slower:

```bash
./skid run town HERCULES_MAX_RTF=0.1
```

While it runs, the largest delay so far is in `launch.log`: `largest delay behind the simulator`.

**Which GPU.** The simulator checks the first one; `export HERC_GPU=1` takes the second. It uses no GPU memory.

**Ending a run early.** Ctrl-C once, then wait up to 2 minutes: the robots' programs write their last files, then the simulator ends. The command returns 130.

**Without the simulator** a stand-in can feed the whole stack: robots follow their commands, rays are cast against the map, there is no physics. How: [HERCULES, tests](../envs/hercules/ros1/README.md#tests).

### On a shared server, from the clone to a run

For a server without a display that you reach with ssh and share with others:

```bash
tmux new -s hercules                       # leave it with Ctrl-b d, come back with: tmux attach -t hercules
export SKID_USER=<your name>               # in every terminal, when several people use one account
export SKID_IMAGE=skid-slam:$SKID_USER     # an image of your own, so that your version does not replace that of somebody else
export SKID_OUTPUTS=<folder for results>   # it may lie on a data disk

git clone -b skid-pp-refactoring https://github.com/sparolab/SKiD-SLAM.git skid-slam-$SKID_USER && cd skid-slam-$SKID_USER
findmnt -T .                               # must not say noexec
./skid setup town                          # after steps 1 and 2 above
./skid run town --dry-run
./skid run town --stop 60
./skid run town
```

- **Is a simulator running already?** `ss -ltn | grep -E ':(4145[123]|12400) '` prints nothing when the ports are free.
- **How far is it?** The run prints its folder. `fleet4_watch.csv` in it gets a line about every 20 seconds, with the simulated time in its second column.
- **After a `git pull`:** `./skid setup town --rebuild`, with the same `SKID_IMAGE`.

## Several people on one machine

The names of containers carry the number of your user, so people with accounts of their own do not meet. A container that belongs to somebody else is refused, not entered or removed.
The image writes files with the number of the user who built it, so each account builds its own, under a name of its own:

```bash
export SKID_IMAGE=skid-slam:exploration-$USER
```

**One account for several people:** each person types in every terminal

```bash
export SKID_USER=<your name>
```

Containers and results are then separate, and the results go to `~/skid_slam_data/outputs_<your name>`. Do not put `SKID_OUTPUTS` into the common `~/.bashrc`. The image is shared; `--rebuild` replaces it for everybody, unless `SKID_IMAGE` names one of your own.

Two simulations at the same time slow each other down, because each takes most of the processors: agree on times. Only one HERCULES simulator can run, and every person needs an Epic licence.

## If something is missing

| Message | What to do |
|---|---|
| `MISSING ...`, `CHECK FAILED ...` | the line names the command or the step |
| `the ANYmal D is not in ...`, `MISSING the ANYmal D of robot2` | `./skid setup campus` (step 2) |
| `the map of the mine is not in ...` | `./skid setup mine` (step 2) |
| `NOTICE: the container ... was made from another image` | when nothing runs in it, [remove it](#the-container) and repeat the command |
| `the container ... belongs to somebody else` | set `SKID_USER` ([several people](#several-people-on-one-machine)) |
| `a disk that lets programs start` | put `SKID_ASSETS_DIR` on a disk that is not mounted `noexec`, repeat step 2 |
| `no HERCULES simulator answers` | start the run on the host with `./skid run town` or `city`, not in the container |
| `THIS MACHINE WAS TOO SLOW` | repeat the run with a lower `HERCULES_MAX_RTF` ([HERCULES](#hercules)) |

What fails for reasons in the code: [known issues](KNOWN_ISSUES.md).
