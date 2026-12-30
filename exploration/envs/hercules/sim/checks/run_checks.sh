#!/bin/bash
# run_checks.sh: does this build behave like the reference build? Starts the simulator eight times through launch.sh (nothing else may use it meanwhile) and prints
# one PASS or FAIL per check; the expected figures are in EXPECTED.md. Exit 0: all passed. Records: <HERC_OUT>/checks_<time>/
set -u; HERE=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); S=$(dirname "$HERE"); . "$S/env.sh"
T=checks_$(date +%m%d_%H%M%S); O=$D/$T; mkdir -p "$O"; open_to_image_user "$O"; BAD=0; L=""; MADE=0
verdict() { if [ "$1" = 0 ]; then echo "PASS  $2"; else echo "FAIL  $2"; BAD=1; fi; }
py() { local s=$1; shift; docker exec -e PYTHONPATH=/work/hardening:/work/checks -e PYTHONDONTWRITEBYTECODE=1 -e OMP_NUM_THREADS=1 -e OPENBLAS_NUM_THREADS=1 "$C" /work/tools/venv/bin/python "/work/checks/$s" "$@"; }
start() { local n=$1; shift; mkdir -p "$O/$n"; "$S/launch.sh" --out "$O/$n" "$@" > "$O/$n/launch.out" 2>&1 & L=$!
  while [ ! -e "$O/$n/READY" ]; do kill -0 $L 2>/dev/null || { echo "      $n did not start:"; tail -3 "$O/$n/launch.out" | sed 's/^/      /'; L=""; return 1; }; sleep 0.5; done; }
finish() { [ -n "$L" ] || return 1; kill -TERM "$L" 2>/dev/null; wait "$L"; local r=$?; L=""; return $r; }
trap '[ -z "$L" ] || finish; [ $MADE = 0 ] || remove_made' EXIT; trap 'exit 130' INT TERM

"$S/launch.sh" --check --map "$S/maps/test_map.json" --noise-preset noise_datasheet || { echo "the start checks failed, nothing was started"; exit 1; }
# 1. the start command: container made, READY, stop, container gone, nothing listens any more
HAD=$(docker inspect -f x "$C" 2>/dev/null)
start start --map "$S/maps/test_map.json" --noise-preset noise_datasheet --robot-bodies --scan-buffer-s 30; r=$?; sleep 3; ss -ltnH | awk '{print $4}' | grep -E ':(4145[123]|12400)$' | sort > "$O/start/listen.txt"; finish; [ $? = 0 ] && [ $r = 0 ]; verdict $? "start and stop (exit 0)"
[ "$(docker inspect -f x "$C" 2>/dev/null)" = "$HAD" ] && ! ss -ltnH | awk '{print $4}' | grep -qE ':(4145[123]|12400)$'; verdict $? "nothing left behind"
f=0; for x in hub.json noise_preset.json robot_distances.json robot_distances.csv imu_true_bias_{Husky1,Go2,Drone1}.csv; do [ -s "$O/start/$x" ] || { echo "      missing: $x"; f=1; }; done; verdict $f "files of a run written"

if [ -z "$HAD" ]; then MADE=1; make_container "$C" || exit 1; elif [ "$(docker inspect -f '{{.State.Running}}' "$C")" != true ]; then docker start "$C" > /dev/null || exit 1; fi
[ "$(grep -c "^$HERC_BIND:4145" "$O/start/listen.txt")" = 3 ] && ! grep -v "^$HERC_BIND:4145" "$O/start/listen.txt" | grep -qv "^127.0.0.1:12400$"; verdict $? "servers listen on $HERC_BIND only: $(tr '\n' ' ' < "$O/start/listen.txt")"

# 2. map in Unreal and in both MuJoCo worlds against the JSON file; map400 is the map of the figures in EXPECTED.md
py make_test_map.py "/out/$T/map400.json" 400 0.35 0.4 > /dev/null
for m in test_map map400; do F=$S/maps/$m.json; [ $m = map400 ] && F=$O/map400.json
  start "shapes_$m" --map "$F" --max-rtf 0 && py check_map.py "/out/$T/shapes_$m/check_map.json" --rays 1000 --hub "/out/$T/shapes_$m/hub.json" > "$O/shapes_$m/check.txt" 2>&1; verdict $? "shapes and rays, $m: $(grep '^rays used' "$O/shapes_$m/check.txt" 2>/dev/null)"; finish; done
# 3. all robots move: IMU, pose, LiDAR and motion against the limits
start motion --map "$S/maps/test_map.json" --max-rtf 0 && py run_full.py "/out/$T/motion" > "$O/motion/driver.txt" 2>&1; finish
py analyze_full.py "/out/$T/motion" > "$O/motion/metrics.txt" 2>&1; r=$?; [ $r = 0 ] && [ "$(grep -c PASS "$O/motion/metrics.txt")" -ge 20 ] && ! grep -q FAIL "$O/motion/metrics.txt"; verdict $? "sensors and motion: $(grep -o PASS "$O/motion/metrics.txt" | wc -l) limits passed, $(grep -o FAIL "$O/motion/metrics.txt" | wc -l) failed; $(tail -1 "$O/motion/driver.txt")"
# 4. command timeout and slow reader
start commands --map "$S/maps/test_map.json" --max-rtf 0 --sample-buffer-s 20 && py test_cmd.py "/out/$T/commands/cmd.json" 27 > "$O/commands/check.txt" 2>&1; r=$?; finish; [ $r = 0 ] && ! grep -q FAIL "$O/commands/check.txt"; verdict $? "command timeout and slow reader: $(grep -c PASS "$O/commands/check.txt") passed"
# 5. a part that dies ends the run with its exit code
for p in unreal:10 go2:11 husky:12; do n=kill_${p%:*}; start $n && { sleep 2; docker exec "$C" kill -9 "$(python3 -c "import json;print(json.load(open('$O/$n/pids.json'))['${p%:*}'])")"; wait $L; r=$?; L=""; [ $r = "${p#*:}" ]; }; verdict $? "killed ${p%:*}: exit code ${r:-none}, expected ${p#*:}"; done
echo; [ $BAD = 0 ] && echo "all checks passed; records in $O" || echo "NOT all checks passed; records in $O"; exit $BAD
