#!/usr/bin/env bash
# docker/run.sh SCENE: the command it would run, with a stand-in for docker (nothing is started).
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd); t=$(mktemp -d); trap 'rm -r "$t"' EXIT; fail=0
printf '#!/bin/bash\n[ "$1" != ps ] || exit 0\nexit 0\n' > "$t/docker"; chmod +x "$t/docker"
run() { env -i PATH="$t:$PATH" HOME="$t" "$@" bash "$here/../../docker/run.sh" $W --dry-run 2>&1 || true; }
has() { grep -qF -- "$2" <<< "$3" && echo "ok: $1" || { echo "FAIL: $1: $2 not in: $3"; fail=1; }; }
hasnt() { ! grep -qF -- "$2" <<< "$3" && echo "ok: $1" || { echo "FAIL: $1: $2 in: $3"; fail=1; }; }
no=SKID"_NOT_THERE"   # not a known option
W='campus stop:=60'; o=$(run SKID_MATCHER=inlier SKID_INTRA_DESCRIPTOR=inlier SKID_OUTPUTS="$t/o" "$no=1"); x=$(grep 'docker exec' <<< "$o")
has 'the scene is started' 'config:=campus' "$x"; has 'with its words' 'stop:=60' "$x"
has 'a setting goes in' '-e SKID_MATCHER=inlier' "$x"; has 'and the second' '-e SKID_INTRA_DESCRIPTOR=inlier' "$x"; has 'and is printed' 'setting of this run: SKID_MATCHER=inlier' "$o"
hasnt 'a folder of the host does not' 'SKID_OUTPUTS' "$x"; hasnt 'an unknown name does not' "$no" "$x"; has 'and is named' "$no is not a setting" "$o"
hasnt 'without settings nothing is added' ' -e ' "$(W=mine run | grep 'docker exec')"
W=mine; has 'mine' 'config:=mine' "$(run)"; W=town; has 'town asks for its simulator' 'MISSING something of the simulator' "$(run)"; for W in indoor tunnel; do has "$W" "config:=$W" "$(run)"; done; W=nowhere; has 'unknown scene lists them all' 'campus, mine, indoor, tunnel, town, city' "$(run)"
# an image or a container of another version is named (stand-in: the image carries the label $LABEL, the container comes from another image)
printf '#!/bin/bash\ncase "$*" in "image inspect -f {{index"*) echo "$LABEL" ;; "image inspect -f"*) echo sha256:new ;; "inspect -f {{index"*) echo "${OWNER:-}" ;; "inspect -f"*) echo sha256:old ;; "ps "*) [ -z "${OLD:-}" ] || echo 1 ;; esac\n' > "$t/docker"
W=campus; h=$(git -C "$here/../.." rev-parse HEAD 2>/dev/null || true); if [ -n "$h" ]; then
has 'an old image is named' 'NOTICE: the image' "$(run LABEL=0123abc)"; hasnt 'the image of this version is not' 'NOTICE: the image' "$(run LABEL="$h")"; has 'an old container is named' 'NOTICE: the container' "$(run LABEL="$h" OLD=1)"; fi
o=$(W=campus run); has 'a folder that is not set is named' 'SKID_ASSETS_DIR is not set' "$o"; has 'and the one of the results' 'SKID_OUTPUTS is not set' "$o"
hasnt 'folders that are set are not' 'is not set' "$(W=campus run SKID_OUTPUTS="$t/o" SKID_ASSETS_DIR="$t/a")"
if [ -n "$h" ]; then o=$(run LABEL="$h" OLD=1 OWNER=4242); has "another user's container is named" 'belongs to somebody else' "$o"; hasnt 'and neither entered, started nor called old' 'docker ' "$(grep -E '^\+|docker rm' <<< "$o" || true)"
hasnt 'an own container is taken' 'belongs to somebody else' "$(run LABEL="$h" OLD=1 OWNER="$(id -u)")"
# two people with one account: SKID_USER is in every name; without it the user number is
u=$(id -u); has 'the user number is in the name' "--name skid-exploration-$u --label skid.user=$u" "$(run LABEL="$h")"
for p in anna bert; do o=$(run LABEL="$h" SKID_USER=$p); has "$p has a container of her or his own" "--name skid-exploration-$p --label skid.user=$p" "$o"; has "and a volume" "skid-exploration-outputs-$p:/skidpp_outputs" "$o"; hasnt 'SKID_USER does not go into the run' '-e SKID_USER' "$o"; done
has "bert is kept out of anna's container" 'belongs to somebody else (anna)' "$(run LABEL="$h" OLD=1 OWNER=anna SKID_USER=bert SKID_CONTAINER=shared)"
hasnt 'no command removes a container without a condition' 'docker rm' "$(for w in "OWNER=" "OWNER=$u" "OWNER=4242"; do run LABEL=0123abc OLD=1 "$w"; done | grep -v 'If it is yours' || true)"
# a container without an owner label, with an explicit name: anybody can use it, with or without SKID_USER
for p in "SKID_USER=" SKID_USER=anna; do o=$(run LABEL="$h" OLD=1 OWNER= SKID_CONTAINER=skid-colleague SKID_OUTPUTS="$t/o" SKID_ASSETS_DIR="$t/a" "$p"); x=$(grep '^+' <<< "$o")
has "an explicit name goes on working ($p)" '+ docker exec skid-colleague bash -ic' "$x"; hasnt 'and no new container is made' 'docker run' "$x"; hasnt 'nor is it refused' 'somebody else' "$o"; done
has 'an explicit name is taken as it is for a new one' '--name skid-colleague --label' "$(run LABEL="$h" SKID_CONTAINER=skid-colleague)"
has 'a name with other signs is refused' 'letters, digits' "$(run SKID_USER='a b')"; fi
# the notice of an old image comes only when a changed file matters for the scene: a small repository with two commits
r=$t/repo; mkdir -p "$r/docker" "$r/exploration/"{configs,scripts/run,scripts/test,envs/hercules/ros1,docs}; cp "$here/../../docker/run.sh" "$r/docker/"; cp "$here/../configs/known_options.txt" "$r/exploration/configs/"; cp "$here/run/host_settings.sh" "$r/exploration/scripts/run/"
g() { git -C "$r" -c user.name=t -c user.email=t@localhost "$@"; }; g init -q; g add -A; g commit -qm 1; h=$(g rev-parse HEAD)
notice() { local b; b=$(g rev-parse HEAD); : > "$r/$2"; g add -A; g commit -qm "$2"; env -i PATH="$t:$PATH" HOME="$t" LABEL="$b" bash "$r/docker/run.sh" $1 --dry-run 2>&1 | grep -E '^NOTE|^NOTICE: (changed|the image)' || true; }   # what the next commit alone makes it say
for f in exploration/docs/a.md exploration/envs/hercules/ros1/b.sh exploration/configs/town.env exploration/scripts/test/test_c.sh; do hasnt "campus: no notice for $f" NOTICE "$(notice campus "$f")"; done
for f in exploration/configs/flow.env exploration/configs/campus.env exploration/scripts/run_scene.sh exploration/scripts/fetch_assets.sh core.cpp; do has "campus: a notice for $f" "$f" "$(notice campus "$f")"; done
mkdir -p "$r/exploration/docker"; o=$(notice campus exploration/docker/Dockerfile.noetic)
has 'the recipe alone: a note' 'NOTE: only the recipe' "$o"; hasnt 'and no call to build again' 'NOTICE: the image' "$o"
has 'a shell without a scene: every scene matters' exploration/configs/city.env "$(notice --exploration exploration/configs/city.env)"
# the image's user: a group number that the image has already, and root
printf '#!/bin/bash\ncase "$1$2" in imageinspect) exit 1 ;; esac\nexit 0\n' > "$t/docker"; printf '#!/bin/bash\n[ "$1" = -g ] && echo $G || echo $U\n' > "$t/id"; chmod +x "$t/id"; W=campus
o=$(run U=1001 G=100); has 'a group number of the image is not used' 'HOST_UID=1001 --build-arg HOST_GID=1001' "$o"; o=$(run U=1001 G=1005); has 'any other is' 'HOST_UID=1001 --build-arg HOST_GID=1005' "$o"
has 'root is told' 'as a normal user' "$(run U=0 G=0)"; rm "$t/id"
exit $fail
