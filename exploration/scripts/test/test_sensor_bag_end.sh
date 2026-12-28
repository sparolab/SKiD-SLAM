#!/usr/bin/env bash
# SKID_R2_SENSOR_BAG_S: what waits to end the recording is gone after the run, also when the run stops earlier or is killed.
# The lines of run_scene.sh themselves, with stand-ins for rosbag and rosnode; starts no run.
#   bash exploration/scripts/test/test_sensor_bag_end.sh
set -uo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd); t=$(mktemp -d); trap 'rm -rf "$t"' EXIT; fail=0; mkdir "$t/bin"
printf '#!/bin/bash\nexit 0\n' > "$t/bin/rosbag"; printf '#!/bin/bash\necho "$*" >> %s/said\n' "$t" > "$t/bin/rosnode"; chmod +x "$t/bin/"*
{ echo 'trap "$(grep BAG_WAIT:-none '"$here"'/run_scene.sh)" EXIT; trap "exit 143" TERM'
  awk '/^if \[ "\$\{SKID_R2_SENSOR_BAG_S:-0\}" != 0 \]/{p=1} p; p&&/^fi$/{exit}' "$here/run_scene.sh"; echo 'echo $BAG_WAIT > "$RUN/wait"; sleep "$LAST" & wait $!'; } > "$t/part.sh"
grep -q 'rosnode kill /r2_sensor_bag' "$t/part.sh" || { echo "FAIL: the lines of run_scene.sh are not found"; exit 1; }
go() { rm -f "$t/said" "$t/wait"; echo "{\"t\": $1}" > "$t/gt_lio_diag.jsonl"; PATH=$t/bin:$PATH RUN=$t LAST=$2 SKID_R2_SENSOR_BAG_S=100 setsid bash "$t/part.sh" > /dev/null 2>&1 & run=$!; for _ in $(seq 50); do [ -s "$t/wait" ] && break; sleep .1; done; sleep .5; w=$(cat "$t/wait"); }
gone() { for _ in $(seq "$1"); do kill -0 "$w" 2>/dev/null || return 0; sleep .1; done; return 1; }
yes() { if "${@:2}"; then echo "ok: $1"; else echo "FAIL: $1"; fail=1; fi; }
go 50 1; yes "it waits while the run is short of the time" kill -0 "$w"; wait $run; yes "a run that ends earlier takes it along" gone 10; yes "and nothing was told to stop" test ! -e "$t/said"
go 50 60; kill "$run"; wait $run 2>/dev/null; yes "also when the run is ended from outside" gone 10
go 50 60; kill -9 "$run"; wait $run 2>/dev/null; yes "also when the run is killed" gone 80
go 150 3; yes "at its time the recording is ended" grep -q r2_sensor_bag "$t/said"; wait $run
[ $fail = 0 ] && echo "ok: all"; exit $fail
