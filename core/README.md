# core: the C++ library without ROS

The algorithms of SKiD-SLAM and of the map merging and task allocation of SKiD-SLAM++. The ROS packages ([`ros1/`](../ros1), [`ros2/`](../ros2), [`exploration/`](../exploration/README.md)) add this folder to their build and wrap it in nodes. Nothing here includes a ROS header.

## What is in it

Headers are in `include/skid_slam/<part>/`, sources in `src/<part>/`; those of the part `core` are in `src/` itself.

| Part | What it does | CMake target |
| --- | --- | --- |
| `core` | Map fusion between robots: place recognition by SOLiD (or InLiER), registration by KISS-Matcher and small_gicp, PCM, optimization of the transforms between the robots' frames. Start at `map_fusion.hpp` | `skid_core` |
| `link` | Radio link model: which robots hear each other, how many bytes a link carries, a log of all messages | `skid_core` |
| `replay` | Reader of the keyframe files that an exploration run writes; encoder of InLiER keyframes | `skid_core` |
| `exchange` | Message bus for offline replays; every message goes through the link model. Header only | none |
| `coop` | Cooperative exploration: regions of unknown space, bids, the auction (CBBA), meetings, and who steers a robot. Needs Eigen only | `skid_coop` |
| `merge` | One robot's part of the distributed map merging: its registration worker (`commergepp/`) and the map fusion above it | `skid_merge`, program `skid_kiss_register` |
| `intra` | A robot's own loop closures and the checks they must pass | `skid_intra` |

| Other folders | |
| --- | --- |
| `commergepp/` | The registration worker, a Python process that `merge` starts for each robot. It finds overlapping keyframes of two robots and registers them, by SOLiD and KISS-Matcher or by [Commerge++](https://github.com/sparolab/Commerge) with InLiER. `setup_env.sh` makes its Python environment (Python 3.11) |
| `test/` | Unit tests (GoogleTest) and their data |
| `tools/` | Programs for developers that compute parts of a recorded run again: auctions and meetings (`coop/`), a robot's own loops (`intra/`), map merging (`replay/`). A run does not use them |

## Use it in a CMake project

```bash
git submodule update --init      # SOLiD, KISS-Matcher and small_gicp in thirdparty/
```

```cmake
add_subdirectory(<repository>/core skid_core)
target_link_libraries(my_program PRIVATE skid_core)
```

It needs CMake 3.16, a C++17 compiler, PCL, GTSAM, Eigen, TBB, FLANN and LZ4. [`docker/Dockerfile.noetic`](../docker/Dockerfile.noetic) lists the packages for Ubuntu 20.04. CMake downloads ROBIN, a part of KISS-Matcher, so the first configuration needs a network.

`coop` also builds alone, with Eigen and without the submodules: `cmake -S core/src/coop -B build_coop`.

| Option (all off by default) | Adds | Also needs |
| --- | --- | --- |
| `SKID_BUILD_MERGE` | `skid_merge`, `skid_kiss_register` | jsoncpp, pkg-config |
| `SKID_BUILD_INTRA` | `skid_intra`, the tool `intra_replay` | yaml-cpp |
| `SKID_WITH_INLIER` | InLiER as descriptor | submodule `thirdparty/InLiER` |
| `SKID_BUILD_REPLAY` | the tool `skid_replay`, and `skid_merge` | `SKID_WITH_INLIER`, jsoncpp, zlib |
| `SKID_CORE_BUILD_TESTS` | program `skid_core_tests` | GoogleTest |
| `SKID_COOP_BUILD_TESTS` | program `skid_coop_tests`, and the tools in `tools/coop/` | GoogleTest |

## Test it

```bash
./skid test core
```

This builds the library with all its tests in the exploration image and runs them ([which code is tested](../CONTRIBUTING.md#tests)). By hand, from the root of the repository:

```bash
cmake -S core -B build -DCMAKE_BUILD_TYPE=Release -DSKID_CORE_BUILD_TESTS=ON \
  -DSKID_COOP_BUILD_TESTS=ON -DSKID_BUILD_MERGE=ON -DSKID_BUILD_INTRA=ON
cmake --build build -j4
ctest --test-dir build --output-on-failure -j2
```

All four options are needed for the full set: `SKID_CORE_BUILD_TESTS` alone leaves out the tests of `coop`, `merge` and `intra`, without a message. `ctest` runs each test in a process of its own, because KISS-Matcher keeps some memory after every registration; do not run `skid_core_tests` as a whole. Each test of that program may use 16 GiB of address space (`SKID_TEST_MEMORY_LIMIT`, in bytes).

The tests of the Python worker are not part of this: [CONTRIBUTING](../CONTRIBUTING.md#tests).
