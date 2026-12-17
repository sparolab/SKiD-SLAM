# hexplore_rf_sim

Gazebo pose에서 RF 관측을 만드는 ROS 1 package다. **2026-11-23부터 여섯 환경의
공통 실행 모델은 `distance_only`로 고정**한다. `observation.launch`도 기본값은 같다.
Campus를 포함한 `run_scene.sh`의 모든 환경은
벽·재질·가림·투과·반사·회절·안테나 방향을 RF 계산에 사용하지 않는다.
Sionna/NumPy/GPU나 준비된 RF mesh 없이 ROS Python의 표준 라이브러리로 계산한다.

```text
d = max(송수신 안테나 사이 3D 거리, 1 m)
gain = min(1, (299792458 / (4*pi*frequency_hz*d))^2)
RSSI [dBm] = tx_power_dbm + 10*log10(gain)
```

주파수·송신 출력·기체→안테나 위치 보정은 기존 config를 사용한다. 여섯 환경 모두
2.412 GHz, 12 dBm, 5 Hz다. 1 m 이하는 1 m 값으로 제한해 중첩 위치의 발산을 막는다.
무작위 fading/noise를 추가하지 않으며 고도 차이도 거리에 포함한다.
`distance_min_m`은 launch 인자로 조절할 수 있다.

기존 `/sionna_observation/links`와 `/status`의 형식, 12개 방향 링크,
시간/epoch/오래된 입력/고정 anchor 검사는 유지한다. `backend=distance_only`,
`scene_id=<scenario>_distance_only`, `config_id` 접미사 `:distance_only_fspl_v1`,
빈 Sionna/Mitsuba/DrJit 버전으로 실제 모델을 기록한다. `path_count=1`은 분석식으로
계산한 링크 1개이며 벽이 없는 가시 경로를 측정했다는 뜻이 아니다.
좌표·거리·방향은 links 메시지에 추가하지 않는다. 기존 RSSI gradient/TARE 소비자는
같은 topic에서 RSSI만 받는다. 주행용 LiDAR/충돌 지도와 RF 도착 임계값은 별도다.

기본 실행에는 추가 환경변수가 필요 없다. `run_scene.sh`는
`HEX_RF_MODEL=sionna_rt`를 거절하고, `experiment.launch`도 거리 모델을 명시한다.
따라서 과거 GPU/RT 환경변수가 남아 있어도 일반 환경 실행에서 벽 효과를 켜지 않는다.
gradient 반경 4 m/이력 30 s/추정용 노이즈 하한 1 dB/IDENTIFIABLE 필수 조건 해제는
`hexplore_server_bringup/config/rssi_common.yaml`에서 모든 환경에 공통 적용한다.
이 1 dB는 추정의 불확실성 하한이며 RSSI에 잡음을 넣는 설정이 아니다.

아래의 과거 RT 자료를 위한 저수준 `observation.launch`의
`propagation_model:=sionna_rt`와 worker 프로토콜은 남아 있지만 여섯 환경의 공통
실행에서는 사용하지 않는다. 직접 worker에 보내는 기존 init은 모델 생략 시 RT다.

아래 내용은 **기존 Sionna RT 모드의 계약·검증 기록**이다. 당시의 경로·별도 launch
일부는 정리되었으며, 현재 일반 실행의 모델과 재현 명령은 위 설정을 따른다.

## Opt-in real fixed-anchor flat scene (2026-11-12)

`config/flat_fixed_anchor.yaml` and `launch/flat_fixed_anchor_observation.launch`
select one **physical Sionna transmitter `tx-anchor_1`**, fixed at world
`[0,0,2]` m, and the two physical Scouts. This is separate from the existing
moving-peer experiment; Garage/Campus configs, solver options, and legacy
radio selections are preserved. The worker creates the fixed installation
before reporting ready and rejects snapshot attempts to change its position,
orientation, or power. On every Gazebo ModelStates callback, the sensor verifies
that the actual `anchor_1` model matches that installation within 0.1 mm and
0.0001 rad (all axes, including yaw). The initial missing model prevents RF;
movement, rotation, malformed state, or loss after verification latches
`FIXED_SOURCE_CONTRACT_FAILED`. Pending and in-flight measurements are suppressed
until node restart, even if a later model state returns to the expected pose.
This is sensor infrastructure validation, never a navigation pose input.
Both moving endpoints are independently obtained from
the same real `/gazebo/model_states` callback; absent models cause waiting,
never substituted spawn coordinates or a copied peer pose.

The bundled Sionna mesh reproduces all six faces of the sole collision box in
`hexplore_server_bringup/worlds/flat_fixed_anchor.world`: 1000×1000×0.2 m,
center `[0,0,-0.1]`, floor top `z=0`. XML/PLY/world/metadata SHA-256 values,
scenario identity, bounds, and the visual-only anchor installation are checked
at startup. The declared material is **uncalibrated ITU concrete**, using the
existing 0.1 m paired-boundary slab approximation; this is not a measured RF
calibration. Dynamic robot-body RF occlusion is not modeled.

The unchanged physical PathSolver uses 2.412 GHz, 12 dBm, isotropic vertical
polarization, LOS/reflection/refraction. All six directed links are solved:
anchor→each Scout, each Scout→anchor, and both existing Scout peer directions.
No path-loss formula replaces ray tracing. `SionnaLinkObservation` adds only
`tx_source_type` (`fixed_anchor` or `moving_peer`); `tx_id` is physical source
identity and `source_stamp` remains the observation timestamp. No source or
receiver coordinates, bearing, range, or anchor goal are published on links.
Full physical snapshots remain infrastructure diagnostics. GT marker publication
is disabled for this opt-in config (legacy marker behavior is unchanged).

Reproduce the no-Gazebo sensor preflight into a fresh output directory:

```bash
python3 ros1/server/communication/hexplore_rf_sim/scripts/validate_fixed_anchor_rf.py \
  --output-dir /absolute/fresh/fixed_anchor_sensor_preflight
```

This calls the actual worker with 20 explicitly **synthetic ModelStates**
fixtures, both non-collinear own-local paths under 4 m, at 0.2 s source-stamp
spacing. `results.json` contains actual solved RF plus synthetic own-local
odometry suitable for consumer preflight, without anchor truth coordinates;
`infrastructure_truth.json` separately records exact physical snapshots,
actual instantiated transmitter names, hashes, and solver outputs. It checks
both anchor→Scout powers change, peer links remain present, and mutating the
fixed installation fails. It is not Gazebo motion, physical approach success,
registration success, or an online policy result.

## Opt-in Campus sensor support (2026-11-10)

`config/campus.yaml` and `launch/campus_observation.launch` select the existing
Sionna RT worker with the actual `campus_scout.world` collision/visual DAE.
Garage configuration, defaults, converter and RF solver are unchanged.
The Campus asset contains 2,450 nested geometry instances, 1,131,979 vertices and
1,929,134 triangles. `convert_campus_scene.py` applies every ancestor/child
COLLADA matrix and the loaded world's z=1 transform, preserves every surface
triangle, and records source/world/generated-file hashes and material bindings.
It does not substitute a flat plane, crop the environment, or decimate it.
Non-surface COLLADA line primitives are recorded but do not become RF surfaces.

All Campus surfaces currently use **uncalibrated ITU concrete with nominal
0.1 m surface thickness**. Texture/material names are not treated as measured
permittivity, vegetation attenuation, or surveyed wall thickness. This is a
declared simulation material approximation, not physically validated Campus RF.
Robot bodies/dynamic objects do not occlude paths. The sensor consumes Gazebo
physical poses only to generate radio measurements; no new GT input is added
to SLAM, exploration, registration or control.

The opt-in node checks the scenario, pinned metadata SHA-256, original DAE/world
and generated PLY/XML hashes, bounds and declared material model at startup.
Selecting Campus with Garage metadata (or the reverse) fails closed.
The fixed base antenna is `[-14,-10,2.84596]` m: approximately 2.2 m above the
actual mesh floor; checked planar clearance is approximately 5.65 m.
The two active Scouts yield six independent directed calculations including
both Scout-to-Scout directions; neither reverse power nor direction is copied.

Static screening and actual standalone RF evidence are saved under
`results/ral_validation_20261110/campus_sensor_01` at the workspace root.
The checked 6 m and 30 m pairs each produced both directed RF measurements;
four computations took 0.030–0.119 s after a 0.689 s scene load, peak RSS about
591 MB. These are static sensor tests, not a Gazebo/FAST-LIO/TARE/Commerge smoke
or evidence that RSSI guidance improves exploration. Ground/clearance checks
also do not establish traversable connecting routes or settled robot poses.

Reproduction tools (all output paths must be fresh):

```bash
python3 ros1/server/communication/hexplore_rf_sim/scripts/convert_campus_scene.py \
  --source-dae ros1/robot/thirdparty/aede/src/vehicle_simulator/mesh/campus/meshes/campus.dae \
  --world ros1/server/hexplore_server_bringup/worlds/campus_scout.world \
  --expected-source-sha256 07c2235017ee43aa7e573a84bf233c45fad8c8efec13ebbada70298a74a66f17 \
  --output-dir /absolute/fresh/campus_assets
python3 ros1/server/communication/hexplore_rf_sim/scripts/validate_campus_rf.py \
  --config ros1/server/communication/hexplore_rf_sim/config/campus.yaml \
  --layouts results/ral_validation_20261110/campus_sensor_01/mesh_screened_layouts.json \
  --output-dir /absolute/fresh/campus_rf_validation
```

The conversion command deliberately refuses overwrite. A different asset
directory requires a separately updated, hash-pinned configuration; do not
silently point the current config at changed geometry.

## 격리 환경 설치

```bash
cd Hexplore   # repository root
ros1/tools/setup/setup_sionna_rt.sh
```

설치 위치와 버전은 다음처럼 고정돼 있다.

- Python 3.11.13: `/root/third_party_envs/python`
- virtual environment: `/root/third_party_envs/sionna_rt_2.1.0`
- Sionna RT 2.1.0 / Mitsuba 3.9.1 / DrJit 1.5.0
- Garage scene: `/root/third_party_assets/multi_robot_tare_sionna/garage_v2`
- dependency lock: `requirements-sionna-rt.lock`

ROS Noetic의 system Python 3.8과 system library는 바꾸지 않는다. Sionna RT는
Apache-2.0이며 설치된 wheel의 `METADATA`와 `LICENSE`를 그대로 보존한다.

## 동작 계약

ROS node는 `/gazebo/model_states` 한 callback에서 robot1/2/3 pose를 함께 읽고,
고정 base radio를 더해 하나의 snapshot을 만든다. base pose에
`base_to_antenna_xyz/rpy`를 적용하고 Gazebo quaternion을 Sionna의
`[alpha(z), beta(y), gamma(x)]` orientation으로 변환한다. local map 원점과 RViz
overlay는 읽지 않는다.

Python 3.11 worker와는 최대 65,536 byte newline JSON만 교환한다. worker가 바쁜
동안에는 pending snapshot 하나만 보존하며 새 입력이 오면 이전 pending 값을
덮어쓰고 drop counter를 올린다. 동일 simulation stamp는 pause로 처리하고 새
snapshot을 만들지 않는다. stamp가 감소하면 run ID를 증가시키고 과거 run의
결과를 거부한다. worker가 늦거나 종료돼도 ROS node와 기존 navigation/energy/
Commerge process는 계속 실행된다.

기능 출력은 다음 두 topic뿐이다.

- `/sionna_observation/links`: base/robot1/robot2/robot3 사이 self-link를 제외한
  방향성 12개 링크
- `/sionna_observation/status`: worker 상태, run/snapshot ID, queue drop, stale,
  invalid/error counter와 마지막 계산시간/age

`/sionna_observation/radio_markers`는 Gazebo world truth를 쓰는 시각화 전용
MarkerArray다. 서버/로봇 안테나 설치 위치를 확인하는 용도이며 descriptor, 통신
전달, 정합, TARE 또는 navigation 입력으로 연결되지 않는다. 서버 안테나는
robot1 배치·충전 staging bay의 tripod를 가정해 world
`[5.0, 17.0, 2.3270246]`에 둔다. 이 위치의 mesh floor top은
`z=0.1270246 m`이므로 바닥 위 높이는 `2.2 m`다.

`VALID`, `NO_PATH`, `COMPUTE_ERROR`, `STALE_INPUT`, `STALE_RESULT`를 구분한다.
`NO_PATH`와 오류의 gain/RX power는 ROS message에서 NaN, JSONL에서 `null`이고
0 dBm으로 바꾸지 않는다. 위치와 전체 snapshot은 진단용 JSONL에만 남으며 TF,
map, pose, scan, waypoint, `cmd_vel`, 통신 제어 topic은 publish하지 않는다.

## 수신전력 정의

단일 isotropic V-polarized 송수신 안테나에서 Sionna의 유효 complex path
coefficient `a`를 사용한다.

```text
path_gain_linear = sum_path(real(a)^2 + imag(a)^2)
path_gain_db = 10 log10(path_gain_linear)
simulated_rx_power_dbm = tx_power_dbm + path_gain_db
```

절대 경로 감쇠를 지우는 unit-energy normalization은 하지 않는다. 송신자가 다른
전력을 한 peer의 RSS로 합치지 않으며, 간섭·noise·SINR·MAC·beacon 수신·packet
delivery를 모델링한 값도 아니다.

## 실행

```bash
source /opt/ros/noetic/setup.bash
source $HEX_WS/devel/setup.bash

# 실제 Sionna 계산 acceptance
python3 ros1/server/communication/hexplore_rf_sim/scripts/\
run_sionna_rt_acceptance.py \
  --config ros1/server/communication/hexplore_rf_sim/config/garage.yaml \
  --worker ros1/server/communication/hexplore_rf_sim/scripts/sionna_rt_worker.py \
  --results-dir /tmp/sionna_acceptance

# 단독 observer launch(이미 Garage/Gazebo가 실행 중일 때)
roslaunch hexplore_rf_sim garage_observation.launch \
  log_dir:=/tmp/multi_robot_tare_sionna

# 실행 중인 Garage observer의 GT 안테나 배치를 별도 RViz에서 확인
roslaunch hexplore_rf_sim garage_radio_visualization.launch

# 전체 Garage stack에서 opt-in
roslaunch hexplore_server_bringup garage.launch \
  use_global_initial_pose:=false enable_sionna_observation:=true \
  sionna_observation_log_dir:=/tmp/multi_robot_tare_sionna
```

현재 검증된 backend는 `llvm_ad_mono_polarized`다. 이 호스트의 CUDA PathSolver는
OptiX가 생성 PTX intrinsic을 지원하지 않아 중단되므로, config만 CUDA로 바꿔
검증됐다고 간주하면 안 된다.

## 선택형 application 전달 소비자

다음 옵션은 observer를 바꾸는 것이 아니라 `/sionna_observation/links`의 실제
`tx_id/rx_id`, run/snapshot/source stamp, 상태와 수신전력을 별도 개발용
capacity/delay 설정에 연결한다. 기본값은 OFF다.

```bash
roslaunch hexplore_server_bringup garage.launch \
  use_global_initial_pose:=false rviz:=false \
  enable_communication:=true communication_launch_loopback_agents:=true \
  communication_topology:=$(rospack find scout_comm_system)/config/topology_loopback_three_scouts.yaml \
  communication_channels:=$(rospack find scout_comm_system)/config/communication_channels_loopback.yaml \
  enable_commerge_registration:=true commerge_transport_mode:=comm \
  enable_sionna_observation:=true enable_application_link_emulation:=true \
  application_link_config:=$(rospack find scout_comm_system)/config/sionna_wl1837mod_ofdm_link.yaml
```

한 방향의 TCP/UDP는 같은 application service budget을 쓰고, service 완료 뒤에만
실제 socket에 공개된다. schema 2 기본 설정은 TI WL1837MOD datasheet의 2.4 GHz
20 MHz SISO OFDM 수신 감도(PER 10% 미만)를 rate admission 경계로 쓰고, 각 rate의
DATA/ACK airtime에서 무경쟁 payload ceiling을 계산한다. 이는 선택한 시뮬레이션
장비 설정이지 실제 Scout 장착 장비를 확인한 결과나 측정 goodput이 아니다.
`sionna_application_link.yaml`의 10/2/0.25 Mbit/s 값은 출처 없는 기존 회귀 fixture로
격리했다. 어느 설정도 NetEm이나 완전한 Wi-Fi PHY/MAC가 아니며 peer 링크 6개는
계속 관측 전용이다. 상세 근거와 Garage 결과는
`docs/garage_sionna_map_merge_integration_20260929.md`를 참고한다.

상세 장면 provenance, 실제 수치, Commerge 공존 결과와 미구현 경계는
`docs/sionna_rt_observation_integration_20260929.md`에 기록한다.
