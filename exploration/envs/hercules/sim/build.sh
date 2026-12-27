#!/bin/bash
# build.sh [--fetch-only]: fetches HERCULES and everything else at pinned versions, applies patches/, builds in a container of the Unreal image, runs the
# offline checks and writes VERSION. Safe to run again: what is there with the right checksum is kept. Needs on the host: docker, git, curl, python3.
set -eu -o pipefail; S=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); . "$S/env.sh"; B=$C-build; HC=$H/HERCULES
say() { echo "== $*"; }; no() { echo "build.sh: $*" >&2; exit 1; }
for t in git curl; do command -v $t > /dev/null || no "$t is missing on this machine"; done
if [ "${1:-}" != --fetch-only ]; then
  docker info > /dev/null 2>&1 || no "docker does not answer: start the docker service, or add your user to the docker group"
  docker image inspect "$IMAGE" > /dev/null 2>&1 || no "image $IMAGE is not on this machine: README, step 1 (Epic licence), then docker pull $IMAGE"
  docker image inspect -f '{{join .RepoDigests " "}}' "$IMAGE" | grep -q "$IMAGE_TESTED" || say "note: this image is not the tested one ($IMAGE_TESTED)"
  ! docker inspect "$B" > /dev/null 2>&1 || no "a container named $B exists (a build that is running or was killed): remove it with docker rm -f $B if it is yours"
fi
mkdir -p "$H" "$D"; [ "$(df --output=avail -BG "$H" | tail -1 | tr -dc 0-9)" -ge 15 ] || no "less than 15 GB free at $H: set HERC_HOME to another disk"
printf '#!/bin/sh\nexit 0\n' > "$H/.exec_test"; chmod +x "$H/.exec_test"; "$H/.exec_test" 2> /dev/null || { rm -f "$H/.exec_test"; no "programs cannot run from $H (a disk mounted with noexec): set HERC_HOME to a folder on another disk"; }; rm -f "$H/.exec_test"
rm -f "$H/VERSION"      # no VERSION = no finished build

# A transfer that stands still for 30 s is ended and tried again, up to 5 times
export GIT_HTTP_LOW_SPEED_LIMIT=1000 GIT_HTTP_LOW_SPEED_TIME=30 GIT_TERMINAL_PROMPT=0
again() { local n; for n in 1 2 3 4 5; do "$@" && return 0; echo "   try $n failed: $*" >&2; sleep $((n * 3)); done; return 1; }
say "fetch files (downloads.txt)"
while read -r want place url; do
  case $want in \#*|'') continue;; esac; f=$H/$place
  if [ -s "$f" ] && [ "$(sha "$f")" = "$want" ]; then continue; fi
  mkdir -p "$(dirname "$f")"; again curl -sSfL --connect-timeout 20 --speed-limit 1000 --speed-time 30 -o "$f.part" "$url" < /dev/null || no "cannot fetch $url"
  [ "$(sha "$f.part")" = "$want" ] || no "wrong checksum: $url (file $f.part)"; mv "$f.part" "$f"
done < "$S/downloads.txt"

repo() {   # repo FOLDER URL COMMIT [sparse paths]: exactly this commit, without history
  local d=$H/$1 u=$2 c=$3; shift 3; [ "$(git -C "$d" rev-parse HEAD 2>/dev/null || true)" != "$c" ] || return 0
  say "fetch $u at $c"; [ -d "$d/.git" ] || git init -q "$d"; git -C "$d" remote get-url origin > /dev/null 2>&1 || git -C "$d" remote add origin "$u"
  [ $# = 0 ] || git -C "$d" sparse-checkout set --no-cone "$@"
  again git -C "$d" fetch -q --depth 1 ${1:+--filter=blob:none} origin "$c" || no "cannot fetch $u"; again git -C "$d" -c core.autocrlf=false checkout -q "$c" || no "cannot check out $c"
}
repo HERCULES "$HERCULES_URL" "$HERCULES_COMMIT"
repo cosys_blocks "$COSYS_URL" "$COSYS_COMMIT" /Unreal/Environments/Blocks/Blocks.uproject /Unreal/Environments/Blocks/Content/ /LICENSE /THIRD_PARTY_LICENSES.md
repo vk/Vulkan-Headers "$VKH_URL" "$VKH_COMMIT"
repo vk/Vulkan-Loader "$VKL_URL" "$VKL_COMMIT"

say "patches"
if git -C "$HC" apply --reverse --check "$S"/patches/*.patch 2>/dev/null; then echo "already applied"
elif [ -z "$(git -C "$HC" status --porcelain)" ]; then git -C "$HC" apply --whitespace=nowarn "$S"/patches/*.patch; echo "applied"
else no "$HC has other changes: remove that folder and run build.sh again"; fi
# HERCULES leaves out the Blocks project file and its content (its .gitignore); they come from Cosys-AirSim, on which HERCULES is based
cp -r "$H/cosys_blocks/Unreal/Environments/Blocks/"{Blocks.uproject,Content} "$HC/Unreal/Environments/Blocks/"
if [ ! -d "$HC/external/rpclib/rpclib-2.3.0" ]; then mkdir -p "$HC/external/rpclib"; python3 -m zipfile -e "$H/downloads/rpclib-2.3.0.zip" "$HC/external/rpclib"; fi
if [ ! -d "$HC/AirLib/deps/eigen3/Eigen" ]; then mkdir -p "$HC/AirLib/deps/eigen3"; T=$(mktemp -d); python3 -m zipfile -e "$H/downloads/eigen-3.4.0.zip" "$T"; cp -r "$T"/eigen-3.4.0/Eigen "$HC/AirLib/deps/eigen3/"; rm -rf "$T"; fi
mkdir -p "$H/tools/uv"; tar xzf "$H/downloads/uv.tar.gz" -C "$H/tools/uv" --strip-components=1
[ "${1:-}" != --fetch-only ] || { say "fetched, nothing built"; exit 0; }

say "build in container $B ($CPUS cores); log: $H/build.log"
cp "$S/requirements.txt" "$S/build_in_container.sh" "$H/tools/"
open_to_image_user "$H"
trap remove_made EXIT; trap 'exit 130' INT TERM HUP
make_container "$B" || no "docker could not make the container $B"
JOBS=$(( CPUS > 0 ? CPUS : 1 ))
docker exec -e JOBS="$JOBS" "$B" bash /work/tools/build_in_container.sh > "$H/build.log" 2>&1 & W=$!      # in the background, so that a signal is acted on at once
wait $W || { grep -nE "error:|ERROR|Error |^FAIL" "$H/build.log" | tail -15; tail -5 "$H/build.log"; no "the build failed, see $H/build.log"; }
[ -s "$LIB" ] || no "no plugin library was built, see $H/build.log"
grep -E "^PASS|^FAIL" "$H/build.log" | cut -d' ' -f1 | sort | uniq -c | sed 's/^/offline checks: /'; grep "third method" "$H/build.log" | tail -1 || true
cat > "$H/VERSION" <<V
simulator=$SIM_VERSION
upstream=$HERCULES_URL
upstream_commit=$HERCULES_COMMIT
patches_sha256=$(patches_sha)
sources_sha256=$(sources_sha)
library_sha256=$(sha "$LIB")
image=$IMAGE
image_id=$(docker image inspect -f '{{.Id}}' "$IMAGE")
built=$(date -u +%FT%TZ)
V
say "done"; cat "$H/VERSION"
