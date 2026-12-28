#!/usr/bin/env bash
# No script test may start a run: where the workspace is built (the image, a colleague's container) such a test starts the
# simulator. Every call of a starter in scripts/test/test_*.sh has to be one that ends before anything starts: a syntax check
# (bash -n), docker/run.sh with --dry-run, or run_profile.sh with a stop time that is no number.
#   bash exploration/scripts/test/test_no_run_started.sh [folder]
set -uo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd); d=${1:-$here/test}; fail=0; n=0
word='("[^"]*"|[^[:space:]"|;&]+)'   # one argument
while IFS= read -r l; do
  f=${l%%:*}; r=${l#*:}; c=${r#*:}
  [[ "$c" =~ ^[[:space:]]*# ]] && continue
  n=$((n + 1))
  case "$c" in
    *docker/run.sh*) [[ "$c" == *--dry-run* ]] && continue ;;
    *run_profile.sh*) [[ "$c" =~ run_profile\.sh\"?[[:space:]]+$word[[:space:]]+([^[:space:]]+) && ! "${BASH_REMATCH[2]//\"/}" =~ ^([0-9]|\$|-) ]] && continue ;;
  esac
  echo "FAIL: $(basename "$f") may start a run: $c"; fail=1
done < <(grep -nHE '(\b(bash|sh|exec|source|setsid|timeout [0-9]+)( -[a-z]+)*|(^|[;&|(]))[[:space:]]*"?[^[:space:]"]*(run_profile|run_scene|run_hercules|docker/run|scene_runs/[a-z_]*)\.sh|(^|[;&|(]|\bsetsid|\bexec|\btimeout [0-9]+)[[:space:]]*(roslaunch|roscore|gzserver|gazebo)\b' "$d"/test_*.sh | grep -v 'bash -n ' | grep -v '/test_no_run_started\.sh:')
[ "$fail" = 0 ] && echo "ok: no script test starts a run ($n calls looked at)"
exit "$fail"
