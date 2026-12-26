#!/usr/bin/env bash
# Images / a short video of the rovers in a running simulation (scripts/run.sh first), from the level's chase camera:
#   scripts/capture.sh NAME [N_FRAMES=1] [DT=0.5]   -> runs/NAME.png (1 frame) or runs/NAME.mp4 (needs ffmpeg in $JAZZY_CT)
# One picture of all robots from a place around them, without the simulator's overlays:
#   VIEW="AZIMUTH DISTANCE HEIGHT [FOV=50] [WxH=1920x1080]" scripts/capture.sh NAME      deg (Unreal's axes), m, m above the ground
# Drive the rovers meanwhile (e.g. tools/fleet_check.py, scripts/explore.sh).
set -euo pipefail
source "$(dirname "$0")/env.sh"
NAME=${1:?usage: scripts/capture.sh NAME [N_FRAMES] [DT]}; N=${2:-1}; DT=${3:-0.5}
SHOTS="$MARE/Saved/Screenshots/LinuxEditor"
mkdir -p "$MARE/Saved/skidsharp" "$SHOTS" && cp "$ENV_DIR/unreal/capture_frames.py" "$MARE/Saved/skidsharp/"
ARGS="$N $DT"; [ -z "${VIEW:-}" ] || { read -r A D H F S <<< "$VIEW"; N=1; ARGS="view $A $D $H ${F:-50} ${S:-1920x1080}"; }
BEFORE=$(ls "$SHOTS" 2>/dev/null | sort)
docker compose -f "$MARE/docker/linux/compose.yaml" run --rm -T -e MARE_SUITE unreal bash -lc \
  "\$UE_ROOT/Engine/Binaries/ThirdParty/Python3/Linux/bin/python3 -I /work/MARE-Lunar-Simulator/Saved/skidsharp/capture_frames.py $ARGS" </dev/null 2>&1 | grep CAP
sleep 2
NEW=$(comm -13 <(echo "$BEFORE") <(ls "$SHOTS" | sort) | grep "\.png$" || true)
[ -n "$NEW" ] || { echo "no new frames in $SHOTS" >&2; exit 1; }
TMP="$ENV_DIR/runs/.frames_$NAME"; rm -rf "$TMP"; mkdir -p "$TMP"; i=0
for f in $NEW; do mv "$SHOTS/$f" "$TMP/$(printf %04d $i).png"; i=$((i + 1)); done
if [ "$N" = 1 ]; then
  mv "$TMP/0000.png" "$ENV_DIR/runs/$NAME.png"; echo "runs/$NAME.png"
else
  docker exec "$JAZZY_CT" ffmpeg -loglevel error -y -framerate "$(python3 -c "print(round(1/$DT, 3))")" \
    -i "/ws/exploration/envs/unreal/mare/runs/.frames_$NAME/%04d.png" -vf "scale=960:-2,format=yuv420p" -c:v libx264 "/ws/exploration/envs/unreal/mare/runs/$NAME.mp4"
  echo "runs/$NAME.mp4 ($i frames)"
fi
rm -rf "$TMP"
