#!/usr/bin/env bash
# The H1 humanoid for MARE (setup.sh runs this after building MARE; needs $JAZZY_CT): the plugin unreal/MAREHumanoid,
# the model's meshes (MuJoCo Menagerie) and the walking policy (NVIDIA Isaac Lab), into MARE's Plugins/ and Saved/.
#   scripts/setup_h1.sh         JOBS=6: compile with 6 processes
set -euo pipefail
source "$(dirname "$0")/env.sh"
H1="$MARE/Saved/skidsharp/h1"; mkdir -p "$H1/assets"
# A changed model is imported again on the next run.
cmp -s "$ENV_DIR/unreal/h1/h1.xml" "$H1/h1.xml" || rm -rf "$MARE"/Content/MuJoCoImports/{h1.uasset,h1_Assets}
cp "$ENV_DIR"/unreal/h1/{h1.xml,LICENSE,export_policy.py} "$H1/"

URL=https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1/Isaac/IsaacLab/PretrainedCheckpoints/rsl_rl/Isaac-Velocity-Rough-H1-v0/checkpoint.pt
SHA=15710657f43b714ddfe249d1a56db1d27682fb7801101f88dbe5a6bf17898a88
if ! echo "$SHA  $H1/policy.pt" | sha256sum -c --status 2>/dev/null; then
  curl -fsSL -o "$H1/policy.pt.part" "$URL" || { echo "Could not download the H1 policy from $URL; put the file at $H1/policy.pt and run this again" >&2; exit 1; }
  echo "$SHA  $H1/policy.pt.part" | sha256sum -c --status || { rm -f "$H1/policy.pt.part"; echo "$URL is not the tested policy (sha256 $SHA)" >&2; exit 1; }
  mv "$H1/policy.pt.part" "$H1/policy.pt"
fi

MESHES=https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/0b8773ab17a2472e819ac366cd9f73d4df352435/unitree_h1/assets
for f in $(grep -o 'file="[^"]*\.stl"' "$H1/h1.xml" | cut -d'"' -f2); do
  [ -s "$H1/assets/$f" ] || { curl -fsSL -o "$H1/assets/$f.part" "$MESHES/$f" && mv "$H1/assets/$f.part" "$H1/assets/$f"; } ||
    { echo "Could not download $MESHES/$f" >&2; exit 1; }
done
# Meshes to GLB with URLab's own script, and the policy's weights, in $JAZZY_CT.
docker exec "$JAZZY_CT" bash -c 'set -e; W=/ws/exploration/envs/unreal/mare/thirdparty/MARE-Lunar-Simulator; H=$W/Saved/skidsharp/h1
  python3 $H/export_policy.py $H/policy.pt $H/policy.bin
  [ -s $H/assets/torso_link.glb ] && exit 0
  [ -x /opt/h1_tools/bin/pip ] || { apt-get install -y -qq python3-venv >/dev/null; python3 -m venv /opt/h1_tools; }
  /opt/h1_tools/bin/pip install -q trimesh numpy scipy networkx Pillow
  /opt/h1_tools/bin/python $W/Plugins/UnrealRoboticsLab/Scripts/clean_meshes.py $H/h1.xml >/dev/null; rm -f $H/h1_ue.xml'

rm -rf "$MARE/Plugins/MAREHumanoid/Source"; mkdir -p "$MARE/Plugins/MAREHumanoid"
cp -rp "$ENV_DIR"/unreal/MAREHumanoid/* "$MARE/Plugins/MAREHumanoid/"
[ ! -d "$MARE/.git" ] || grep -qx /Plugins/MAREHumanoid/ "$MARE/.git/info/exclude" || printf '/Plugins/MAREHumanoid/\n/Content/MuJoCoImports/\n' >> "$MARE/.git/info/exclude"
docker compose -f "$MARE/docker/linux/compose.yaml" run --rm -T unreal bash -lc "\$UE_ROOT/Engine/Build/BatchFiles/Linux/Build.sh Linux Development \
  -Project=/work/MARE-Lunar-Simulator/Moon_Simulator.uproject -TargetType=Editor -EnablePlugin=UnrealRoboticsLab+MAREMuJoCoBridge ${JOBS:+-MaxParallelActions=$JOBS}"
echo "H1 ready: ROBOT=h1 scripts/run.sh"
