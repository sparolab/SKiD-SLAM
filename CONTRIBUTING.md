# Contributing

The exploration and the command `./skid` are on this branch only; `main` holds the mapping. Base a change to either of them on this branch.

## Tests

```bash
./skid test                  # start scripts, settings and patches
./skid test scripts fence    # only the script tests whose name contains "fence"
./skid test eval             # programs that judge a run, the Python part of the region agreement, the merge
./skid test core             # C++ library: built with all its tests in a temporary folder, then run
./skid test all              # all three groups
```

No test starts a simulator. On the host, `./skid test` runs in a new container on the code **in the exploration image**. To test a change, commit it and build the image again first, or work [with a mounted checkout](#a-mounted-checkout).

Most script tests also run directly on the host, on the files as they are: `bash exploration/scripts/test/run_all.sh [PATTERN]`. `test_stale_display.sh` needs Xvfb there, `test_body_check.sh` needs g++.

`./skid test` does not cover the tests below. Type them in `./skid shell`, from `/opt/skid-slam`:

| Tests | Command |
| --- | --- |
| Commerge++ worker of the map merging | `for t in core/commergepp/test_*.py; do "$SKID_COMMERGEPP_PYTHON" "$t" \|\| break; done` |
| navigation of the ANYmal and start of the robots | `cd exploration/ros1/skid_exploration && python3 -m pytest -p no:cacheprovider test/art test/planner/test_start_look_around.py` |
| settings and bridge of town and city | `cd exploration/envs/hercules/ros1/test && bash test_settings.sh && python3 -m pytest -p no:cacheprovider test_launch.py test_bridge.py test_chain_nodes.py` |
| a package's own C++ tests, for example the drone's | `(cd /skidpp_ws && catkin build skid_aerial_navigation --no-deps --catkin-make-args all tests)`, then the programs `/skidpp_ws/devel/lib/skid_aerial_navigation/aerial_*_test` |

The tests of the ROS 2 packages: [exploration/ros2](exploration/ros2/README.md).

A complete run takes hours. Check a change with the tests, then with a short start (`./skid run campus --stop 100`, and `./skid check` beside it), and only then with a complete run and `./skid eval`.

## How code gets into the image

`./skid setup` builds the exploration image from the **last commit** of your checkout, pushed or not. Uncommitted changes are not in it; the command says so. After a commit:

```bash
./skid setup --rebuild
```

The environments come from Docker's build cache, the packages are compiled again. `./skid run` tells you when files that the scene uses have changed since the image was built. A container made from the older image stays until you remove it; `./skid run` names it and the command.

Mapping images (`./skid setup mapping --rebuild`, `mapping-ros2`) are built from the files in the folder, committed or not.

### A mounted checkout

For frequent changes, use the image without the repository and mount your checkout:

```bash
mkdir -p /tmp/skid_ctx && git bundle create /tmp/skid_ctx/skid-slam.bundle HEAD
docker buildx build -f exploration/docker/Dockerfile.noetic --target env --load \
  --build-arg HOST_UID=$(id -u) --build-arg HOST_GID=$(id -g) -t skid-slam:exploration-env /tmp/skid_ctx
docker run -d --name skid-env --init --shm-size 2g -v "$PWD":/opt/skid-slam \
  -v <results folder>:/skidpp_outputs -v <folder of downloaded files>:/opt/skid_assets skid-slam:exploration-env
docker exec -it skid-env bash

# inside, once, and after every change of a patch or a submodule
git submodule update --init
bash exploration/scripts/setup/setup_workspace.sh --env campus-ros1
# inside, after every change of C++ code or messages; with a package name only that package
skid-build-ws
```

After the first build, `./skid run`, `check`, `eval` and `test` work in this container on the mounted files. Do not build into a workspace that a run is using.

## Patches of third-party code

The submodules stay at their upstream commits. Our changes are patches in [`exploration/patches/`](exploration/patches/README.md), put on by `exploration/scripts/setup/setup_workspace.sh`; never commit inside a submodule.

- `patches/<name>.patch` is the whole change to `exploration/thirdparty/<name>`. Their order does not matter.
- `patches/after_cute/*.patch` all change the same tree, GBPlanner 3, after the patch that CUTE-Planner brings. They build on each other: **the order is that of the `gb_apply` lines in `setup_workspace.sh`**, not the alphabet.
- `patches/after_cute_ros2/` is the same for ROS 2, put on by `setup_planner_ros2.sh`.

To add one to `after_cute/`, put it at the end. `setup_workspace.sh` needs it in five places: its file name, the checksum `want`, the `gb_apply` line, the line that takes it off again (reverse order, so first), and the check whether all patches are on, which asks for the last one. `./skid test scripts patches` finds a missing place. It tries the patches on the real sources only where `setup_workspace.sh` has fetched them.

## Settings

Every setting of a run is a variable `SKID_*` (for the HERCULES simulator `HERCULES_*`).

- `exploration/configs/flow.env` holds what is the same in every scene. A scene file, such as `campus.env`, holds only what belongs to its place.
- `NAME=VALUE` is fixed. `NAME?=VALUE` is a default that the command line can replace.
- `exploration/configs/known_options.txt` lists every name found in the sources. It is generated: after adding or removing a name, type

  ```bash
  bash exploration/scripts/run/known_options.sh
  ```

- `exploration/configs/options.tsv` is the table behind `./skid options`: name, class (`user`, `advanced`, `internal`), default, values, meaning. It is written by hand: add a row for a new name in the same change, and more in [GUIDE_config.md](exploration/docs/GUIDE_config.md) when one line does not explain it.
- `./skid test scripts options` fails when the list, the table and the sources differ.

## Conventions

- **ROS-free code apart.** Algorithms are in `core/` and `exploration/common/`; the ROS 1 and ROS 2 packages are nodes around them.
- **New behaviour is off by default**, behind a setting of its own, and switched on in a profile. A wrong value stops the run before it starts, with one line that says why.
- **No ground truth in a run.** The simulator's true poses are for the evaluation; settings that would feed them to the map merging are refused.
- **Limits are not loosened to make a run pass**: level gate, dense check, PCM, body clearances. Report the run instead.
- **Names**: packages `skid_*`, settings `SKID_*`. Third-party names stay as they are.
- **Scripts** explain themselves in the comment at the top. For a file in `cli/`, that comment is the text of `./skid help COMMAND`.
- **C++17** and Python 3; Python that runs in ROS 1 nodes must work with Python 3.8.
- **English** in code, comments, commits and documents. When behaviour changes, change its guide in the same commit, and say what is not tested.
- **Results** are reported as measured. Say whether a number comes from a run, a replay of a recording or a unit test.
