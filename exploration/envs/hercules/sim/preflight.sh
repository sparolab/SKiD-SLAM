#!/bin/bash
# preflight.sh MAP PRESET OUT ('' = not given): everything launch.sh needs before the start. It changes nothing and starts nothing.
# One line per check; a failed one says what to do. Exit code of the first failure:
# 20 image  21 build  22 GPU or driver  23 disk  24 map or noise preset  25 port in use  26 docker or container
set -u; S=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); . "$S/env.sh"; MAP=$1; PRE=$2; OUT=$3; RC=0
ok()  { echo "check ok:     $1"; }
bad() { echo "CHECK FAILED: $2" >&2; [ $RC != 0 ] || RC=$1; }

if ! docker info > /dev/null 2>&1; then bad 26 "docker does not answer: start the docker service, or add your user to the docker group"
else
  if docker image inspect "$IMAGE" > /dev/null 2>&1; then ok "image $IMAGE"
  else bad 20 "image $IMAGE is not on this machine: link your Epic account to GitHub and accept the licence (README, step 1), then docker login ghcr.io and docker pull $IMAGE"; fi
  if docker inspect "$C" > /dev/null 2>&1; then
    if container_mounts_ok "$C"; then ok "container $C exists and will be used"
    else bad 26 "a container named $C exists but does not use $H, $D and this folder: set HERC_CONTAINER to another name, or remove it if it is yours"; fi
  else ok "container $C will be created and removed again"; fi
fi

missing=
for f in "$LIB" "$H"/HERCULES/Unreal/Environments/Blocks/{Blocks.uproject,Binaries/Linux/libUnrealEditor-Blocks.so} "$H/HERCULES/PythonClient/go2/go2_mujoco_bridge.py" \
         "$H/go2/menagerie/go2.xml" "$H/go2/policies/robot_lab/policy.pt" "$H/vk/install/lib/libvulkan.so.1" "$H/tools/venv/bin/python"; do
  [ -e "$f" ] || [ -L "$f" ] || missing="$missing ${f#"$H"/}"; done
if [ -n "$missing" ] || [ ! -s "$H/VERSION" ]; then bad 21 "no finished build in $H (missing:${missing:- VERSION}): run build.sh, or set HERC_HOME to the folder of your build"
elif v=$("$S/version.sh"); then ok "build: version $(version_field simulator), HERCULES $(version_field upstream_commit | cut -c1-8), patches $(version_field patches_sha256 | cut -c1-8), library $(version_field library_sha256 | cut -c1-8), built $(version_field built)"
else bad 21 "$(grep -E 'CHANGED' <<< "$v" | head -1)"; fi

if ! command -v nvidia-smi > /dev/null; then bad 22 "nvidia-smi not found: install the NVIDIA driver"
elif g=$(nvidia-smi -i "$GPU" --query-gpu=name,driver_version --format=csv,noheader 2>/dev/null) && [ -n "$g" ]; then ok "GPU $GPU: $g"
else bad 22 "GPU $GPU does not answer: see nvidia-smi for the numbers and set HERC_GPU"; fi

p=$(realpath -m "$OUT"); while [ ! -d "$p" ]; do p=$(dirname "$p"); done      # nearest folder that exists
free=$(df --output=avail -BG "$p" | tail -1 | tr -dc 0-9)
if [ ! -w "$p" ]; then bad 23 "cannot write to $p: choose another --out, or set HERC_OUT"
elif [ "$free" -lt "$MIN_FREE_GB" ]; then bad 23 "only $free GB free at $p, $MIN_FREE_GB GB wanted: free some space, or set HERC_OUT to another disk"
else ok "$free GB free at $p"; fi

if [ -z "$MAP" ]; then ok "no --map: empty flat ground"
elif m=$(python3 "$S/check_inputs.py" map "$MAP"); then ok "map $m"; else bad 24 "map not usable, correct the file: $m"; fi
if [ -n "$PRE" ]; then if m=$(python3 "$S/check_inputs.py" preset "$PRE"); then ok "noise preset $m"; else bad 24 "noise preset not usable, correct the file: $m"; fi; fi

case $HERC_BIND in 127.0.0.1) ;; 0.0.0.0) ok "HERC_BIND=0.0.0.0: ports 41451-41453 will be open to other machines, without a password";; *) bad 25 "HERC_BIND must be 127.0.0.1 or 0.0.0.0";; esac
if ! l=$(ss -ltnH 2>/dev/null); then bad 25 "cannot list the open ports: install iproute2 (ss)"
else
  busy=$(awk '{print $4}' <<< "$l" | grep -oE '[0-9]+$' | grep -xE '4145[123]|12400' | sort -u | tr '\n' ' ')
  if [ -n "$busy" ]; then bad 25 "port ${busy% } in use: another simulator is probably running, stop it first (ss -ltnp shows the process)"; else ok "ports 41451-41453 and 12400 free"; fi
fi
exit $RC
