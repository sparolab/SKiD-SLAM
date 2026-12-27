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
W=mine; has 'mine' 'config:=mine' "$(run)"; W=town; has 'town stops' 'not in this version yet' "$(run)"; W=nowhere; has 'unknown scene lists the four' 'campus, mine, town, city' "$(run)"
exit $fail
