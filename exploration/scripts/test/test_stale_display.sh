#!/usr/bin/env bash
# The headless display after a container was stopped and started again: the lock file of the killed server is removed only
# when nothing answers on the display and its number does not belong to a display server. Needs Xvfb; uses displays :91 and
# :92, which must be free; starts no run.
#   bash exploration/scripts/test/test_stale_display.sh
set -uo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd); guard=$here/run/scene_runs/runtime_guard.py; t=$(mktemp -d); fail=0; pids=()
for n in 91 92; do [ ! -e /tmp/.X$n-lock ] && [ ! -e /tmp/.X11-unix/X$n ] || { echo "display :$n is in use"; exit 2; }; done
end() { [ ${#pids[@]} = 0 ] || kill "${pids[@]}" 2>/dev/null; wait 2>/dev/null; rm -rf "$t" /tmp/.X91-lock /tmp/.X11-unix/X91 /tmp/.X92-lock /tmp/.X11-unix/X92; }; trap end EXIT
yes() { if "${@:2}"; then echo "ok: $1"; else echo "FAIL: $1"; fail=1; fi; }
no() { ! "$@"; }
lock() { rm -f "/tmp/.X$1-lock"; printf '%10d\n' "$2" > "/tmp/.X$1-lock"; chmod 444 "/tmp/.X$1-lock"; }
answers() { DISPLAY=:$1 python3 "$guard" display; }
clear() { python3 "$guard" clear-stale-display ":$1" 2> "$t/said"; }
said() { grep -q "$1" "$t/said"; }
server() { Xvfb ":$1" -screen 0 640x480x24 > "$t/x$1" 2>&1 & pids+=($!); srv=$!; for _ in $(seq 40); do answers "$1" && return; kill -0 $srv 2>/dev/null || return 1; sleep .1; done; return 1; }
sleep 300 & other=$!; pids+=($other)

# 1. a killed server leaves lock and socket; the number in the lock is now another program's
server 91; kill -9 $srv; wait $srv 2>/dev/null
yes "a killed server leaves its lock and socket" test -f /tmp/.X91-lock -a -S /tmp/.X11-unix/X91
lock 91 $other
yes "with that lock a new server refuses to start" no server 91
clear 91; yes "the lock and socket are removed" test ! -e /tmp/.X91-lock -a ! -e /tmp/.X11-unix/X91; yes "and it is said" said removed
yes "the other program still runs" kill -0 $other
yes "a new server starts" server 91

# 2. a real server is running
clear 91; yes "a running server keeps its lock and socket" test -f /tmp/.X91-lock -a -S /tmp/.X11-unix/X91; yes "and answers" answers 91
cp /tmp/.X91-lock "$t/right"; lock 91 $other
clear 91; yes "a server that listens is left alone, whatever number its lock holds" test -f /tmp/.X91-lock -a -S /tmp/.X11-unix/X91; yes "and it is said" said listening
yes "and it answers" answers 91; rm -f /tmp/.X91-lock; cp "$t/right" /tmp/.X91-lock

# 3. a display server that does not answer (yet)
cp "$(command -v sleep)" "$t/Xvfb"; "$t/Xvfb" 300 & quiet=$!; pids+=($quiet); sleep .2; lock 92 $quiet
clear 92; yes "the lock of a display server that does not answer is left" test -f /tmp/.X92-lock; yes "and it is said" said Xvfb

# 4. other contents
rm -f /tmp/.X92-lock; echo none > /tmp/.X92-lock; clear 92; yes "a lock without a number is left" test -f /tmp/.X92-lock
sleep 0 & gone=$!; wait $gone; lock 92 $gone; clear 92; yes "a lock of a program that has ended is removed" test ! -e /tmp/.X92-lock
clear 92; yes "no lock: nothing is said" test ! -s "$t/said"

# 5. the lines of run_scene.sh themselves, with :92 in place of :98
awk '/^if ! python3 "\$HERE\/runtime_guard.py" display; then/{p=1} p; p&&/^fi$/{exit}' "$here/run_scene.sh" | sed 's/:98/:92/g' > "$t/part.sh"
part() { DISPLAY=:92 HERE=$here/run/scene_runs bash -euo pipefail "$t/part.sh" 2> "$t/said"; }
yes "the part of run_scene.sh is found" grep -q Xvfb "$t/part.sh"
lock 92 $other; yes "run_scene.sh starts the display beside a stale lock" part; yes "and it answers" answers 92
x=$(tr -d ' ' < /tmp/.X92-lock); yes "a second run uses the same server" part; yes "which is the same process" test "$(tr -d ' ' < /tmp/.X92-lock)" = "$x"
kill "$x"; for _ in $(seq 40); do [ -e /tmp/.X92-lock ] || break; sleep .1; done; lock 92 $quiet
yes "without a display it ends" no part; yes "with the server's own words" said 'Xvfb: .*already active for display 92'
[ $fail = 0 ] && echo "ok: all"; exit $fail
