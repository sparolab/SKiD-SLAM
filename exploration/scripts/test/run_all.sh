#!/usr/bin/env bash
# run_all.sh [PATTERN]     every test of this folder whose name contains PATTERN, one line for each; the output of a test only when it fails.
# TEST_JOBS (default 4) run at the same time; a test that takes longer than TEST_TIMEOUT_S (default 300) has failed.
set -uo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); export logs; logs=$(mktemp -d); trap 'rm -rf "$logs"' EXIT
one() {
  local name; name=$(basename "$1")
  case "$name" in *.py) set -- python3 "$1" ;; *) set -- bash "$1" ;; esac
  if timeout "${TEST_TIMEOUT_S:-300}" "$@" > "$logs/$name" 2>&1 < /dev/null; then echo "ok    $name"
  else echo "FAIL  $name"; sed 's/^/      /' "$logs/$name" | tail -25; touch "$logs/failed.$name"; fi
}
export -f one
mapfile -t tests < <(find "$here" -maxdepth 1 \( -name 'test_*.sh' -o -name 'test_*.py' \) -name "*${1:-}*" | sort)
[[ ${#tests[@]} -gt 0 ]] || { echo "no test matches '${1:-}'" >&2; exit 2; }
printf '%s\0' "${tests[@]}" | xargs -0 -P "${TEST_JOBS:-4}" -I{} bash -c 'one "$1"' _ {}
failed=$(find "$logs" -name 'failed.*' | wc -l)
echo "$((${#tests[@]} - failed)) of ${#tests[@]} passed"
[[ $failed == 0 ]]
