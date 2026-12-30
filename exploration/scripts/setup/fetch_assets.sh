#!/usr/bin/env bash
# Get the files of the runs that are not in this repository, from their public origin, into one folder: SKID_ASSETS_DIR
# (default /opt/skid_assets, where ./skid mounts the host folder of that name). Run it in the exploration container.
#   bash exploration/scripts/setup/fetch_assets.sh mine        the mine scene (about 110 MB to download, 270 MB on disk)
#   bash exploration/scripts/setup/fetch_assets.sh anymal_d    ANYmal D: model and policy, and its controller built for them (about 2 minutes)
#   bash exploration/scripts/setup/fetch_assets.sh check       what is there and what is missing, per scene; downloads nothing
# Every file has its URL at a fixed version and its sha256 in configs/assets.txt. A file with the right hash is not downloaded again.
# Every Gazebo scene needs the ANYmal D (robot2); town and city need nothing from here.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); list=$here/../../configs/assets.txt; A=${SKID_ASSETS_DIR:-/opt/skid_assets}
die() { echo "fetch_assets.sh: $*" >&2; exit 2; }
right() { [ -s "$A/$2" ] && [ "$(sha256sum < "$A/$2" | cut -d' ' -f1)" = "$1" ]; }
hold=$here/../../ros1/skid_tbai/anymal_d/anymal_d_hold.hpp   # this repository's addition to the policy's node

check() {   # one line per scene and robot
  local miss
  miss=$(for f in large_mine_abandoned/lc_mine/untitled2.dae large_mine_abandoned/smaze_wall/model.config common_models/grass_plane/model.config; do [ -s "$A/gazebo_maps/$f" ] || echo "$f"; done)
  echo "campus, indoor, tunnel, mine: need the ANYmal D; the mine also its map"
  echo "mine: $([ -z "$miss" ] && echo ready || echo "NOT ready, run: bash exploration/scripts/setup/fetch_assets.sh mine")"
  if [ -x "$A/anymal_d/ws/devel/lib/tbai_ros_bob/simple_blind" ] && [ -s "$A/anymal_d/anymal_d.urdf" ]; then echo "ANYmal D: ready"
  else echo "ANYmal D: NOT ready, run: bash exploration/scripts/setup/fetch_assets.sh anymal_d (until then no Gazebo scene starts)"; fi
  echo "HERCULES: its maps are in the repository; the simulator is built on the host: envs/hercules/sim/README.md"
}
fetch() {   # all files of one set
  local set=$1 s h f u n=0
  while read -r s h f u; do
    [ "$s" = "$set" ] || continue
    n=$((n + 1)); right "$h" "$f" && continue
    mkdir -p "$(dirname "$A/$f")"; echo "  $f"
    curl -fsSL --retry 3 -o "$A/$f.part" "$u" || die "cannot download $u"
    [ "$(sha256sum < "$A/$f.part" | cut -d' ' -f1)" = "$h" ] || die "$u is not the expected file (sha256, configs/assets.txt); left as $A/$f.part"
    mv "$A/$f.part" "$A/$f"
  done < <(grep -v '^#' "$list")
  echo "$set: $n files there, every sha256 right"
}

case "${1:-}" in
  check) check; exit 0 ;;
  mine|anymal_d) mkdir -p "$A" 2>/dev/null; [ -w "$A" ] || die "$A is not a writable folder. Start the container with SKID_ASSETS_DIR=<host folder> (./skid does it), or set SKID_ASSETS_DIR here" ;;
  *) sed -n '2,8p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 2 ;;
esac
# The ANYmal D's controller is built and started in this folder. On a disk mounted noexec that fails late, so ask first.
if [ "$1" = anymal_d ]; then
  t=$A/.can_start_$$; printf '#!/bin/sh\nexit 0\n' > "$t"; chmod +x "$t"; ok=1; "$t" 2>/dev/null || ok=0; rm -f "$t"
  [ $ok = 1 ] || die "$A is on a disk mounted noexec, no program can start there, and the ANYmal D's controller is one. Take a folder on another disk for SKID_ASSETS_DIR (findmnt -T <folder> shows the mount)"
fi
if [ "$1" = mine ]; then
  fetch mine
  for t in large_mine_abandoned common_models; do tar -xJf "$A/gazebo_maps/$t.tar.xz" -C "$A/gazebo_maps"; done
  check | grep mine; exit 0
fi

# ---- ANYmal D ----
D=$A/anymal_d; T=${SKID_TBAI_ENV:-/opt/tbai}; src=$T/ws/src/tbai_ros
[ -d "$src/tbai_ros_bob" ] || die "no tbai sources in $src (SKID_TBAI_ENV; the exploration image has them)"
fetch anymal_d
sed "s#package://gazebo_robotic_assets/resources/anymal_d/#file://\$(arg env_d)/model/anymal_d/#" "$D/model/anymal_d/urdf/anymal.urdf" > "$D/anymal_d.urdf"
cp "$src/tbai_ros_bob/config/config_anymal_d_blind.yaml" "$D/"
(cd "$D/policy" && sha256sum anymal_model_action12_anymal_d_blind.pt > SHA256SUMS)
cat > "$D/policy/hf" <<'HF'
#!/bin/bash
# stands in for "hf download <repo> <file> --local-dir <dir>": the policy is here already (SHA256SUMS), nothing is downloaded
f=$3; d=${5:-.}; mkdir -p "$d"; here=$(dirname "$(readlink -f "$0")"); d=$(readlink -f "$d"); cd "$here" && grep " $f\$" SHA256SUMS | sha256sum -c --quiet && cp -u "$f" "$d/$f"
HF
cat > "$D/run.sh" <<'RUN'
#!/bin/bash
# run.sh COMMAND [ARGS]: called by skid_tbai's tbai_env.sh inside the tbai environment; adds the policy's workspace and files
d=$(dirname "$(readlink -f "$0")"); source "$d/ws/devel/setup.bash"
export PATH=$d/policy:$PATH TBAI_CACHE_DIR=$d/cache OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
exec "$@"
RUN
chmod +x "$D/policy/hf" "$D/run.sh"; mkdir -p "$D/cache" "$D/ws/src"
for p in tbai_ros_bob tbai_ros_gridmap; do cp -r "$src/$p" "$D/ws/src/"; done
# two changes to the upstream node: the simulator's body state instead of an estimator, and HOLD (anymal_d_hold.hpp)
python3 - "$D/ws/src/tbai_ros_bob/src/simple_blind.cpp" <<'PY'
import sys
f = sys.argv[1]; s = open(f).read()
for a, b in (('new tbai::InekfRosStateSubscriber(nh, stateTopic, urdfString)', 'new tbai::RosStateSubscriber(nh, stateTopic)'),
             ('std::make_unique<tbai::rl::RosBobController>(', 'std::make_unique<BobWithHold>('),
             ('\nint main(', '\n#include "anymal_d_hold.hpp"\n\nint main(')):
    assert s.count(a) == 1, 'simple_blind.cpp is not the pinned version: ' + a
    s = s.replace(a, b)
open(f, 'w').write(s)
PY
cp "$hold" "$D/ws/src/tbai_ros_bob/src/"
echo "building the controller (log: $D/build.log) ..."
env -i HOME="$D" PATH=/usr/bin:/bin LANG=C.UTF-8 bash -eo pipefail -c "source '$T/activate.sh'; cd '$D/ws'; catkin init >/dev/null
  catkin config --extend '$T/ws/devel' --cmake-args -Wno-dev -DCMAKE_BUILD_TYPE=Release >/dev/null; nice catkin build --no-status --no-notify -j${JOBS:-4} -p2 tbai_ros_gridmap tbai_ros_bob" > "$D/build.log" 2>&1 || die "the build failed: $D/build.log"
check | grep 'ANYmal D'
