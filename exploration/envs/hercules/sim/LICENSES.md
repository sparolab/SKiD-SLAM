# Origin and licence of every part

Checked on 2026-12-27 in the named commits. "Fetched" = not in this repository; `build.sh` gets it from its origin (`downloads.txt`: address and sha256; `env.sh`: commit). This is a list, not legal advice.

| part | origin | licence | here |
|---|---|---|---|
| our scripts, `hardening/`, `checks/`, `maps/test_map.json`, `presets/`; the new files `Hercules/*` and `HerculesHubApi.hpp` inside the patches | this project | BSD-3-Clause, the repository's LICENSE | included |
| `patches/`: changes to 13 files of HERCULES (with their context lines) | github.com/lunarlab-gatech/HERCULES `ebbcf6ed`; the lines are from AirSim, Cosys-AirSim or HERCULES | MIT: (c) Microsoft, Codex Laboratories, University of Antwerp; text in `licenses/`. HERCULES adds no notice of its own | patches included, HERCULES fetched |
| Blocks project: `Blocks.uproject` and 9 content files (HERCULES leaves them out) | github.com/Cosys-Lab/Cosys-AirSim `d5f9527d` | MIT as above, for the repository; no separate statement for the content files | fetched |
| `go2_mujoco_bridge.py` (runs the walking policy) | HERCULES `ebbcf6ed`, `PythonClient/go2` | MIT (the repository's LICENSE) | fetched, not changed |
| `hardening/husky.xml`: masses, sizes, limits | values of `husky_description`, github.com/husky/husky `41e15d28` | BSD, (c) 2015 Clearpath Robotics; text in `licenses/` | our file with their values; no mesh |
| Go2 model `go2.xml`, 16 meshes | github.com/google-deepmind/mujoco_menagerie `0b8773ab`, `unitree_go2` | BSD-3-Clause, (c) 2016-2022 HangZhou YuShu Technology ("Unitree Robotics") | fetched with its LICENSE |
| walking policy `robot_lab/policy.pt` (sha256 `9f14cb95...`) | github.com/fan-ziqi/rl_sar `376d42c9`, `policy/go2/robot_lab/policy.pt` | Apache-2.0, (c) 2024-2025 Ziqi Fan (the repository's LICENSE; no separate statement for the weights) | fetched with the LICENSE |
| rpclib 2.3.0 | github.com/rpclib/rpclib | MIT; parts under BSL-1.0, BSD-2-Clause, Apache-2.0 (Cosys-AirSim's THIRD_PARTY_LICENSES.md) | fetched |
| Eigen 3.4.0 | gitlab.com/libeigen/eigen | MPL-2.0 | fetched |
| other parts inside HERCULES (nlohmann/json, CTPL, MAVLink, PX4 tables ...) | see THIRD_PARTY_LICENSES.md of Cosys-AirSim | MIT, Apache-2.0, BSL-1.0, BSD-3-Clause, public domain | fetched with HERCULES |
| Vulkan-Headers, Vulkan-Loader 1.3.283 | github.com/KhronosGroup | Headers: Apache-2.0 or MIT; Loader: Apache-2.0 for most files, the rest "more permissive" by its own statement | fetched, not changed |
| uv 0.14.0; CPython 3.11.18 (python-build-standalone, fetched by uv) | github.com/astral-sh | uv: MIT or Apache-2.0; CPython: PSF-2.0 | fetched |
| Python packages (`requirements.txt`) | PyPI, download.pytorch.org | Apache-2.0: mujoco, absl-py, etils, msgpack. BSD-3-Clause: torch, sympy, mpmath, networkx, jinja2, markupsafe, fsspec, PyOpenGL; numpy with parts under 0BSD, MIT, Zlib, CC0. MIT: glfw, filelock, zipp. PSF-2.0: typing-extensions | fetched |
| clang 12, libstdc++ 10, cmake, rsync, X11 headers | apt.llvm.org, Ubuntu, toolchain PPA, apt.kitware.com | their own | installed in the build container only |
| Unreal Engine 5.2.1 | Epic Games, container image | Unreal Engine EULA: every user accepts it alone | **not included**: no engine file, no engine code, no `.uasset`, no built library |
| noise preset `noise_datasheet` | numbers from the data sheets of Ouster OS1-64, 3DM-GX5-25, Livox Mid-360, ICM-40609-D; bias walks are our choice | facts | included |

**The policy file** has the same sha256 in rl_sar at that commit and in the tested version. `rl_sar_zoo` (`7dd30bdc`), which has no licence file, does not contain it and is not used.
**Not included:** three other Go2 policies that lay beside it in the tested version and were never used by it.
