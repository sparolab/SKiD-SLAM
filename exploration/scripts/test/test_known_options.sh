#!/usr/bin/env bash
# The list of known SKID_* names is what the sources give, and holds what a run sets.
#   bash exploration/scripts/test/test_known_options.sh
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd); list=$here/../configs/known_options.txt
bash "$here/run/known_options.sh" --check
fail=0
# every setting of the run profile and its base condition is known
for f in "$here"/../configs/*.env; do
  while read -r k; do
    grep -qxF "$k" "$list" || { echo "FAIL: $k of ${f##*/} is not a known option"; fail=1; }
  done < <(grep -oE '^SKID_[A-Z0-9_]+' "$f" | sort -u)
done
# a removed switch is not
for k in SKID_RVIZ_STYLE SKID_AFF_THR SKID_TARE_CONFIG; do
  ! grep -qxF "$k" "$list" || { echo "FAIL: removed switch $k is in the list"; fail=1; }
done
[ "$fail" = 0 ] && echo "ok: known options"
exit "$fail"
