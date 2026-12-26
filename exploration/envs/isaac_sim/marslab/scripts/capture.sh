#!/usr/bin/env bash
# A picture of the whole fleet from a running simulation with a humanoid in it, started with CAPTURE=1 scripts/run.sh:
#   VIEW="AZIMUTH DISTANCE HEIGHT [FOV=50] [WxH=1920x1080]" scripts/capture.sh NAME      -> runs/NAME.png
# AZIMUTH: where the camera stands, seen from the middle of the robots, deg from the scene's +x; DISTANCE, HEIGHT above the ground: m.
# LOOK=1.0: height of the point it looks at, m. The simulation pauses while the picture is rendered (path tracing).
set -euo pipefail
cd "$(dirname "$0")/.."
NAME=${1:?usage: VIEW="AZIMUTH DISTANCE HEIGHT [FOV] [WxH]" scripts/capture.sh NAME}
read -r A D H F S <<< "${VIEW:?set VIEW=\"AZIMUTH DISTANCE HEIGHT [FOV] [WxH]\"}"; S=${S:-1920x1080}; O=runs/$NAME.png
rm -f "$O" "$O.error"
printf '{"view": [%s, %s, %s, %s, %s, %d, %d], "out": "%s.png"}\n' "$A" "$D" "$H" "${F:-50}" "${LOOK:-1.0}" "${S%x*}" "${S#*x}" "$NAME" > runs/capture.json.part
mv runs/capture.json.part runs/capture.json
for _ in $(seq 300); do
  [ ! -e "$O" ] || { echo "$O"; exit 0; }
  [ ! -e "$O.error" ] || { echo "no picture: $(cat "$O.error")" >&2; exit 1; }
  sleep 1
done
rm -f runs/capture.json; echo "no picture after 300 s: is the simulation running with CAPTURE=1 (and a humanoid in the fleet)?" >&2; exit 1
