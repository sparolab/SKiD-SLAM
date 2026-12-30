#!/usr/bin/env bash
# town and city from one command on the host: the HERCULES simulator (its own image) together with the SLAM and
# exploration stack (image skid-slam:exploration).
# Called by docker/run.sh; can be called alone.
#   run_hercules_host.sh town|city [stop:=<simulated s>] [seed:=<n>] [other run.launch arguments]
#   --check         only the checks          --before-image   the checks without the stack's image (docker/run.sh, before it builds one)
#   --dry-run       print the commands
# Order: checks; simulator, until its READY file or its end; stack, the same roslaunch line as for the campus; at the end, at Ctrl-C or
# when the simulator dies: first the stack, then the simulator. Only what was started here is ended.
# Environment
#   HERC_LAUNCH      the simulator's start script (default envs/hercules/sim/launch.sh); HERC_HOME, HERC_CONTAINER, HERC_IMAGE are its own
#   HERC_OUT         host folder for the simulator's results (default ~/.cache/skid-hercules/<SKID_USER>)
#   HERCULES_MAX_RTF, HERCULES_PRESET, ... replace the lines with ?= in configs/<scene>.env
#   SKID_IMAGE, SKID_OUTPUTS as for docker/run.sh; SKID_USER, SKID_CONTAINER too; the container is
#                    <SKID_CONTAINER>-hercules, or skid-hercules-<SKID_USER>, and the simulator's (HERC_CONTAINER) hercules-sim-<SKID_USER>
#   HERCULES_READY_TIMEOUT_S (default 300)
# Exit: 0 the run ended by itself at its stop time; 1 it ended otherwise; 2 something is missing; 130 Ctrl-C; 143 TERM or a closed terminal
set -uo pipefail
trap 'exit 130' INT; trap 'exit 143' TERM HUP   # during the checks nothing is running yet
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); root=$(cd "$here/.." && pwd); G=exploration/docs/GUIDE_run_all.md
scene=; stop=; seed=; words=(); check=0; image_too=1; dry=0
while [[ $# -gt 0 ]]; do case "$1" in
  --check) check=1 ;; --before-image) check=1; image_too=0 ;; --dry-run) dry=1 ;;
  stop:=*) stop=${1#stop:=} ;; seed:=*) seed=${1#seed:=} ;; [a-z]*:=*) words+=("$1") ;;
  -h|--help) sed -n '2,/^set -uo/p' "${BASH_SOURCE[0]}" | sed '$d; s/^# \{0,1\}//'; exit 0 ;;
  [a-z]*) [[ -z "$scene" ]] || { echo "one scene at a time: $scene, $1" >&2; exit 2; }; scene=$1 ;;
  *) echo "run_hercules_host.sh: unknown argument '$1'" >&2; exit 2 ;; esac; shift; done
profile=$root/configs/${scene:-none}.env
[[ -f "$profile" ]] && grep -q '^SKID_SIMULATOR=hercules$' "$profile" || { echo "run_hercules_host.sh: '${scene:-}' is not a HERCULES scene (town, city)" >&2; exit 2; }
# shellcheck source=run/host_settings.sh
source "$here/run/host_settings.sh"; host_names || exit 2; if [[ $check == 1 ]]; then pass=(); else host_settings "$root/configs/known_options.txt"; fi   # before the profile adds its own
[[ -z "$stop" ]] || export SKID_STOP_S=$stop; [[ -z "$seed" ]] || export SKID_SEED=$seed
# shellcheck source=run/load_profile.sh
source "$here/run/load_profile.sh"; load_profile "$profile" || exit 2
for v in SKID_STOP_S SKID_SEED; do [[ ${!v} =~ ^[0-9]+$ ]] || { echo "run_hercules_host.sh: $v=${!v} is not a whole number (stop:=, seed:=)" >&2; exit 2; }; done
image=${SKID_IMAGE:-skid-slam:exploration}; name=$hercules_name; sim=${HERC_LAUNCH:-$root/envs/hercules/sim/launch.sh}; H=$root/envs/hercules/ros1
map=$H/maps/$HERCULES_SCENE_MAP.json; preset=$H/presets/$HERCULES_PRESET.json; export HERC_OUT=${HERC_OUT:-$HOME/.cache/skid-hercules/$SKID_USER} HERC_CONTAINER=${HERC_CONTAINER:-hercules-sim-$SKID_USER}
out=$HERC_OUT/${scene}_$(date +%Y%m%d_%H%M%S)_$$
simargs=(--map "$map" --out "$out" --noise-preset "$preset" --seed "$SKID_SEED" --robot-bodies --max-rtf "$HERCULES_MAX_RTF" --scan-buffer-s "$HERCULES_SCAN_BUFFER_S" --lidar-drone "$HERCULES_LIDAR_DRONE")
stackargs=(-d --rm --name "$name" --label "skid.user=$SKID_USER" --init --shm-size 2g --network host -e "TZ=${TZ:-Asia/Seoul}" -e HERCULES_STARTED_BY_HOST=1)
if [[ -n "${SKID_OUTPUTS:-}" ]]; then stackargs+=(-v "$(realpath -m "$SKID_OUTPUTS"):/skidpp_outputs"); else stackargs+=(-v "$outputs_volume:/skidpp_outputs"); fi
line="roslaunch skid_slam run.launch mode:=exploration config:=$scene stop:=$SKID_STOP_S seed:=$SKID_SEED ${words[*]:-}"

# ---- checks: one line for everything that is missing, nothing is started before all are answered ----
bad=0; no() { echo "MISSING $1: $2" >&2; bad=1; }
if ! command -v docker > /dev/null; then no docker "install Docker ($G)"
elif ! docker info > /dev/null 2>&1; then no "access to docker" "the daemon does not answer this user ($G)"
else
  if [[ $image_too == 0 ]]; then :
  elif ! docker image inspect "$image" > /dev/null 2>&1; then no "the image $image" "bash docker/run.sh --exploration --build-only ($G, step 1)"
  elif ! docker run --rm --entrypoint test "$image" -s "/opt/skid-slam/exploration/configs/$scene.env"; then no "the scene $scene in the image $image" "it was built before this version: bash docker/run.sh --exploration --rebuild --build-only"
  elif [[ -n "${SKID_OUTPUTS:-}" ]] && ! { mkdir -p "$SKID_OUTPUTS" && docker run --rm -v "$(realpath -m "$SKID_OUTPUTS"):/o" --entrypoint test "$image" -w /o; }; then   # an image built by another user of this machine
    no "write access to $SKID_OUTPUTS" "the image's user (uid $(docker run --rm --entrypoint id "$image" -u 2> /dev/null)) cannot write there, you are uid $(id -u): build the image yourself under another name (SKID_IMAGE=<name>), or use a folder it can write to"; fi
  if [[ -n "$(docker ps -aq -f "name=^${name}\$")" ]]; then who=0; yours "$name" || who=$?
    if [[ $who == 1 ]]; then no "a free container name $name" "it belongs to somebody else: set SKID_USER to your name ($G, several people)"
    else no "a free container name $name" "one is there, of a run that goes on or was cut off. If it is yours and nothing runs in it: docker rm -f $name; if not, set SKID_USER to your name ($G, several people)"; fi
  fi
fi
[[ -s "$map" ]] && grep -qx "$(sha256sum < "$map" | cut -d' ' -f1)  $(basename "$map")" "$H/maps/SHA256.txt" || no "the map $HERCULES_SCENE_MAP.json" "it is absent or not the file named in maps/SHA256.txt: git checkout -- exploration/envs/hercules/ros1/maps"
[[ -s "$preset" ]] || no "the noise preset $HERCULES_PRESET" "a file of exploration/envs/hercules/ros1/presets"
mkdir -p "$HERC_OUT" "${SKID_OUTPUTS:-$HERC_OUT}" 2> /dev/null; for d in "$HERC_OUT" "${SKID_OUTPUTS:-}"; do [[ -n "$d" ]] || continue
  free=$(df -BG --output=avail "$d" 2> /dev/null | tail -1 | tr -dc 0-9); [[ ${free:-0} -ge ${SKID_MIN_DISK_GB:-10} ]] || no "disk space" "${free:-0} GB free in $d, a run needs ${SKID_MIN_DISK_GB:-10} GB"; done
if [[ ! -x "$sim" ]]; then no "the HERCULES simulator's start script" "$sim ($G, HERCULES)"
else "$sim" --check "${simargs[@]}" >&2 || { echo "MISSING something of the simulator: the lines above name it ($G, HERCULES)" >&2; bad=1; }; fi
[[ $bad == 0 ]] || exit 2
echo "checks: $scene, map $HERCULES_SCENE_MAP, seed $SKID_SEED, stop $SKID_STOP_S s, at most $HERCULES_MAX_RTF x real time (at least $(awk -v s="$SKID_STOP_S" -v r="$HERCULES_MAX_RTF" 'BEGIN { if (r > 0) printf("%.1f h", s / r / 3600); else printf("?") }')), simulator $("$sim" --version 2> /dev/null | head -1)"
[[ $check == 0 ]] || exit 0
if [[ $dry == 1 ]]; then printf '+ %q ' "$sim"; printf '%q ' "${simargs[@]}"; echo; printf '+ docker run '; printf '%q ' "${stackargs[@]}" "$image"; echo; echo "+ docker exec ${pass[*]} $name bash -ic '$line'"; exit 0; fi

# ---- run ----
L=; V=; stack=; asked=; result=1; exec 3>&1 4>&2
# Every docker call has a session of its own: a Ctrl-C in the terminal goes to all programs of its group, and the docker client then gives up.
d() { setsid -w docker "$@"; }
say() { echo "[$(date +%T)] $*"; }
alive() { [[ -n "$1" ]] && kill -0 "$1" 2> /dev/null; }
gone() { for _ in $(seq "$2"); do alive "$1" || return 0; sleep 1; done; ! alive "$1"; }   # PID, seconds
# The run goes on as long as the run command, or the run script writing its last files, is alive in the container. A lost docker client does not mean that it ended.
stack_alive() {
  local r=0; d exec "$name" bash -c 'kill -0 "$(cat /tmp/skid_run.pid)" 2> /dev/null || pgrep -f "[r]un_hercules\.sh" > /dev/null' > /dev/null 2>&1 || r=$?
  [[ $r != 0 ]] || return 0; [[ $r != 1 ]] || return 1; [[ "$(d inspect -f '{{.State.Running}}' "$name" 2> /dev/null)" == true ]]; }
finish() {
  trap '' INT TERM HUP   # also a second Ctrl-C or a closed terminal
  exec 1>&3 2>&4   # a signal during a silent docker call finds its redirection still in force
  if [[ -n "$stack" ]]; then
    if stack_alive; then say 'ending the stack (up to 2 minutes)'; d exec "$name" bash -c 'kill -INT "$(cat /tmp/skid_run.pid)"' > /dev/null 2>&1
      for _ in $(seq 120); do stack_alive || break; sleep 1; done; ! stack_alive || say "the stack did not end by itself; its container is stopped now"; fi
    # the folder of THIS run, from the output of its container: LAST_RUN_HERCULES still names an earlier run when this one ended before it made its folder
    run=$(d exec "$name" sed -n 's#^Run: \(/.*/hercules_run_[A-Za-z0-9]*\)$#\1#p' /tmp/skid_run.log 2> /dev/null | tail -n 1)
    ! alive "$V" || { sleep 1; kill "$V" 2> /dev/null; }
  fi
  if alive "$L"; then say 'ending the simulator'; kill -TERM "$L"; gone "$L" 90 || say "THE SIMULATOR HAS NOT ENDED: PID $L, log $out.log"; fi
  if [[ -n "$stack" ]]; then
    if [[ -n "${run:-}" ]]; then
      for f in "$out"/imu_true_bias_*.csv "$out"/noise_preset.json "$out"/hub.json "$out"/robot_distances.json "$out"/robot_distances.csv; do [[ -e "$f" ]] && d cp -q "$f" "$name:$run/" 2> /dev/null; done
      reason=$(d exec "$name" sed -n 's/^reason=//p' "$run/exit_reason.txt" 2> /dev/null)
      delay=$(d exec "$name" bash -c "grep -aoE 'largest delay behind the simulator [0-9.]+' '$run/launch.log' | awk '{ if (\$6 > m) m = \$6 } END { print m + 0 }'" 2> /dev/null)
      [[ ${reason:-} != STOP=* ]] || result=0
      d exec "$name" cat "$run/stuck_times.txt" 2> /dev/null   # first, and empty unless the drone was watched for being stuck
      echo "ended: ${reason:-no reason recorded}"; echo "results: ${SKID_OUTPUTS:-docker volume $outputs_volume}/${run#/skidpp_outputs/}, simulator $out"
      awk -v d="${delay:-0}" 'BEGIN { exit !(d >= 0.5) }' && echo "THIS MACHINE WAS TOO SLOW: the stack was up to $delay s behind the simulator (limit 0.5 s), do not use the run. Lower the speed, e.g. HERCULES_MAX_RTF=0.1 ($G, HERCULES)" >&2
    else
      echo "ended before a run folder was made; no result. The last lines of the stack:" >&2; d exec "$name" tail -n 5 /tmp/skid_run.log >&2 2> /dev/null
    fi
    d stop -t 20 "$stack" > /dev/null 2>&1
  fi
  [[ -z "$asked" ]] || result=$asked
  exit "$result"
}
trap '' PIPE; trap 'asked=130; finish' INT; trap 'asked=143; finish' TERM HUP
mkdir -p "$out"
say "starting the simulator, log $out.log"
setsid "$sim" "${simargs[@]}" > "$out.log" 2>&1 < /dev/null & L=$!
for ((i = 0; i < ${HERCULES_READY_TIMEOUT_S:-300}; i++)); do [[ -e "$out/READY" ]] && break; alive "$L" || break; sleep 1; done
if [[ ! -e "$out/READY" ]]; then
  if alive "$L"; then echo "the simulator was not ready within ${HERCULES_READY_TIMEOUT_S:-300} s" >&2; else wait "$L"; echo "the simulator ended before it was ready (exit code $?)" >&2; fi
  tail -n 5 "$out.log" >&2; finish
fi
say 'the simulator is ready, starting the stack'
stack=$(d run "${stackargs[@]}" ${SKID_DOCKER_ARGS:-} "$image") || { stack=; echo 'the container of the stack did not start' >&2; finish; }   # its id: only a container made here is ended here
# Detached, with its output in a file that is only followed here: when the viewer is lost, the run goes on.
d exec -d "${pass[@]}" "$name" bash -ic "echo \$\$ > /tmp/skid_run.pid; exec $line > /tmp/skid_run.log 2>&1" || { echo 'the run command did not start' >&2; finish; }
for _ in $(seq 30); do d exec "$name" test -s /tmp/skid_run.pid 2> /dev/null && break; sleep 1; done
setsid docker exec "$name" tail -n +1 -F /tmp/skid_run.log 2> /dev/null & V=$!; told=0
while stack_alive && alive "$L"; do
  [[ $told == 1 ]] || alive "$V" || { told=1; say "the display of the stack's output was lost; the run goes on. Its log: launch.log in the run folder. Ctrl-C ends it as before"; }
  sleep 2
done
alive "$L" || { echo "the simulator ended during the run, log $out.log:" >&2; tail -n 5 "$out.log" >&2; }
finish
