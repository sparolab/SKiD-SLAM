#!/usr/bin/env bash
# docker/run.sh SCENE: the command it would run, with a stand-in for docker (nothing is started).
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); t=$(mktemp -d); trap 'rm -r "$t"' EXIT; fail=0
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
W=mine; has 'mine' 'config:=mine' "$(run)"; W=town; has 'town stops' 'not in this version yet' "$(run)"; for W in indoor tunnel; do has "$W" "config:=$W" "$(run)"; done; W=nowhere; has 'unknown scene lists them all' 'campus, mine, indoor, tunnel, town, city' "$(run)"
# an image or a container of another version is named (stand-in: the image carries the label $LABEL, the container comes from another image)
printf '#!/bin/bash\ncase "$*" in "image inspect -f {{index"*) echo "$LABEL" ;; "image inspect -f"*) echo sha256:new ;; "inspect -f"*) echo sha256:old ;; "ps "*) [ -z "${OLD:-}" ] || echo 1 ;; esac\n' > "$t/docker"
W=campus; h=$(git -C "$here/../.." rev-parse HEAD 2>/dev/null || true); if [ -n "$h" ]; then
has 'an old image is named' 'NOTICE: the image' "$(run LABEL=0123abc)"; hasnt 'the image of this version is not' 'NOTICE: the image' "$(run LABEL="$h")"; has 'an old container is named' 'NOTICE: the container' "$(run LABEL="$h" OLD=1)"; fi
o=$(W=campus run); has 'a folder that is not set is named' 'SKID_ASSETS_DIR is not set' "$o"; has 'and the one of the results' 'SKID_OUTPUTS is not set' "$o"
hasnt 'folders that are set are not' 'is not set' "$(W=campus run SKID_OUTPUTS="$t/o" SKID_ASSETS_DIR="$t/a")"
# only when it matters for the scene: a small repository with two commits
r=$t/repo; mkdir -p "$r/docker" "$r/exploration/"{configs,scripts,envs/hercules/ros1,docs}; cp "$here/../../docker/run.sh" "$r/docker/"; cp "$here/../configs/known_options.txt" "$r/exploration/configs/"
g() { git -C "$r" -c user.name=t -c user.email=t@localhost "$@"; }; g init -q; g add -A; g commit -qm 1; h=$(g rev-parse HEAD)
notice() { : > "$r/$2"; g add -A; g commit -qm "$2"; env -i PATH="$t:$PATH" HOME="$t" LABEL="$h" bash "$r/docker/run.sh" $1 --dry-run 2>&1 | grep '^NOTICE: changed' || true; h=$(g rev-parse HEAD); }
for f in exploration/docs/a.md exploration/envs/hercules/ros1/b.sh exploration/configs/town.env exploration/scripts/test_c.sh; do hasnt "campus: no notice for $f" NOTICE "$(notice campus "$f")"; done
for f in exploration/configs/flow.env exploration/configs/campus.env exploration/scripts/run_scene.sh exploration/scripts/fetch_assets.sh core.cpp; do has "campus: a notice for $f" "$f" "$(notice campus "$f")"; done
has 'a shell without a scene: every scene matters' exploration/configs/city.env "$(notice --exploration exploration/configs/city.env)"
exit $fail
