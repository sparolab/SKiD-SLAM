# What differs from the tested version 3

**Unchanged, byte for byte:** `patches/` give the tested source tree (18 files compared by sha256); `hardening/hercules_client.py`, `hercules_robot.py`, `mj_world.py`; in `checks/`: `geom.py`, `test_cmd.py`, `noise_offline.cpp`, `bodies_offline.cpp`.

| file | changed lines |
|---|---|
| `hardening/launch_sim.py` | line 2: a machine name left out of the comment. Line 7: the path of `UnrealEditor` starts at the home of the image's user (`~ue4`) instead of being written out; same file. `st = {...}`: `LocalHostIp` added, so the RPC servers listen on `HERC_BIND` (default 127.0.0.1) and not on all addresses. New function `who_ended()`: which part ended by itself (exit codes 10, 11, 12) is decided from the exit codes and the hub's last message; before, the order in which the ends showed up could name the wrong part. Only the exit code and the DEAD line change, nothing in a running simulator |
| `hardening/husky.xml` | lines 1 and 3, comment only: source and copyright |
| `hardening/presets/noise_datasheet.json` | the `source` text; no number |
| `checks/check_map.py` | default folder of `hub.json` (always given by `run_checks.sh`) and its help text |
| `checks/noise_test_offline.py`, `gap_test_offline.py` | paths: headers are taken from the patched tree, results go to `_sim/tools` |
| `checks/run_full.py`, `analyze_full.py` | one comment line each |
| `checks/make_test_map.py` | comment; the map's `name` is `test_map` |

**`launch.sh`** (added lines are marked `#+` there):
- folders and names come from `env.sh`, with defaults inside this folder; scripts and presets are found beside `launch.sh`, not under `HERC_HOME`; paths are quoted;
- new `--check` and `--version`; `preflight.sh` runs before anything is created; map and preset are copied after it;
- the container is made from `HERC_IMAGE` if there is none; one that this start made or started is removed or stopped at the end (before: it stayed). It is found by a label of this very start, not by its name (also in `build.sh` and `run_checks.sh`), so two people who start at the same moment cannot remove each other's container; tested with real docker, after the build of 2026-12-27;
- a signal is remembered from the beginning on and handled every 0.5 s, also before the simulator is up (before: a signal in the first moments could be lost); after the end leftovers of this run are killed;
- one line of text for each exit code; the search for our process ends at the run folder's name, so `run1` does not match `run10`;
- for a caller whose id is not 1000, the run folder is opened to the image's user, whose id is 1000 (`env.sh`); the build takes over the folders and gives them back (`build_in_container.sh`).

**New, not part of version 3:** `env.sh`, `preflight.sh`, `check_inputs.py`, `version.sh`, `build.sh`, `build_in_container.sh`, `downloads.txt`, `requirements.txt` (the versions of the tested environment, only the packages that are used), `checks/run_checks.sh`, `maps/test_map.json`.

**The build** does in one go what was done in steps: the tested tree was first built without the hub and later patched and rebuilt. On 2026-12-27
this gave a library with the sha256 of the tested one, `3db71ae4...`. The compiler packages come from archives without fixed versions, so a later build can differ; the checks decide then.
