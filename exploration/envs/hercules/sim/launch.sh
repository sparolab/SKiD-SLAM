#!/bin/bash
# launch.sh [options] [launch_sim.py options]: the one start command of the simulator. Runs it in the foreground, in a container of the Unreal image;
# forwards Ctrl-C/TERM and returns the simulator's exit code. Options, variables, exit codes and files: README.md. Lines marked #+ were added to the tested script.
set -u; STOP=0; trap 'STOP=1' INT TERM HUP                       #+ from here on a signal only sets STOP; what was begun is undone in cleanup
S=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); . "$S/env.sh"   #+ H, D, C as before: HERC_HOME, HERC_OUT, HERC_CONTAINER
tr_path() { local p; p=$(realpath -m "$1"); case $p in "$(realpath -m "$H")"/*) echo "/work/${p#"$(realpath -m "$H")"/}";; "$(realpath -m "$D")"/*) echo "/out/${p#"$(realpath -m "$D")"/}";; *) return 1;; esac; }
OUT=""; MAP=""; PRE=""; A=(); ONLY_CHECK=0
while [ $# -gt 0 ]; do case $1 in
  --check) ONLY_CHECK=1; shift;;                                   #+ only the checks, with the same options; starts nothing
  --version) exec "$S/version.sh";;                                #+
  --out) OUT=$2; shift 2;; --map) MAP=$2; shift 2;; --noise-preset) PRE=$2; shift 2;;
  -h|--help) echo "launch.sh --version | launch.sh [--check] [options of launch_sim.py, below]"; exec python3 "$S/hardening/launch_sim.py" --help;; *) A+=("$1"); shift;; esac; done

W=""; MADE=0; STARTED=0; COUT=""                                   #+
cleanup() {                                                        #+ also after a half-finished start: our processes, then the container if we made or started it
  trap '' INT TERM HUP
  if [ -n "$W" ]; then
    stop; for _ in $(seq 50); do docker exec "$C" pgrep -f "launch_sim.py --out $COUT( |\$)" > /dev/null 2>&1 || break; sleep 0.5; done
    docker exec "$C" pkill -KILL -f "(--out $COUT( |\$)|$COUT/(hub|settings)\.json)" > /dev/null 2>&1
  fi
  if [ $MADE = 1 ]; then remove_made; elif [ $STARTED = 1 ]; then docker stop -t 2 "$C" > /dev/null 2>&1; fi
}
stop() { for p in $(docker exec $C pgrep -f "launch_sim.py --out $COUT( |\$)" 2>/dev/null); do docker exec $C kill -TERM $p 2>/dev/null; done; }
stopped_early() { [ $STOP = 0 ] || { echo "stopped on request before the simulator was up"; exit 0; }; }   #+

[ -n "$OUT" ] || OUT=$D/$(date +%m%d_%H%M%S)
COUT=$(tr_path "$OUT") || { echo "--out must be under $D or $H (HERC_OUT, HERC_HOME)"; exit 2; }
if [ -n "$MAP" ]; then [ -r "$MAP" ] || { echo "cannot read $MAP"; exit 2; }; fi
if [ -n "$PRE" ]; then [ -r "$PRE" ] || PRE=$S/hardening/presets/$PRE.json; [ -r "$PRE" ] || { echo "cannot read the noise preset"; exit 2; }; fi
"$S/preflight.sh" "$MAP" "$PRE" "$OUT"; R=$?; stopped_early; [ $R = 0 ] || exit $R   #+ the checks
[ $ONLY_CHECK = 0 ] || exit 0                                      #+
trap cleanup EXIT                                                  #+
mkdir -p "$OUT" || exit 2; rm -f "$OUT/READY"
if [ -n "$MAP" ]; then cp "$MAP" "$OUT/map.json"; A+=(--map "$COUT/map.json"); fi
if [ -n "$PRE" ]; then cp "$PRE" "$OUT/noise_preset.json"; A+=(--noise-preset "$COUT/noise_preset.json"); fi
open_to_image_user "$OUT"                                          #+ only for a caller whose id is not 1000
if ! docker inspect "$C" > /dev/null 2>&1; then                    #+ no container yet: make it, and remove it at the end
  stopped_early; MADE=1; make_container "$C" || { echo "docker could not make the container $C (message above); for a GPU error install the NVIDIA container toolkit"; exit 26; }
elif [ "$(docker inspect -f '{{.State.Running}}' "$C")" != true ]; then STARTED=1; setsid --wait docker start "$C" > /dev/null || { echo "docker could not start the container $C"; exit 26; }; fi
if docker exec $C pgrep -x UnrealEditor >/dev/null; then echo "a simulator is already running in $C"; exit 2; fi
stopped_early                                                      #+
docker exec -e HUB_EXTRA -e HERC_BIND $C /work/tools/venv/bin/python /work/hardening/launch_sim.py --out "$COUT" "${A[@]}" & W=$!
while kill -0 $W 2>/dev/null; do [ $STOP = 0 ] || stop; sleep 0.5; done; wait $W; R=$?   #+ polls, so that a signal in the first moments is not lost
case $R in                                                         #+ one clear line
  0) ;; 10) echo "exit 10: Unreal ended by itself, see $OUT/unreal.log";; 11) echo "exit 11: the Go2 process ended by itself, see $OUT/go2.log";;
  12) echo "exit 12: the Husky process ended by itself, see $OUT/husky.log";; 13) echo "exit 13: not ready within the limit (--ready-timeout, default 240 s), see $OUT/unreal.log";;
  *) if [ $STOP = 1 ] && [ $R -gt 128 ]; then stopped_early; fi; echo "exit $R: the simulator did not run, see above and $OUT";; esac
exit $R
