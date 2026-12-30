#!/usr/bin/env bash
# The patches of patches/after_cute/ and setup_workspace.sh agree, and apply in setup_workspace.sh's order (no ROS, nothing is built).
#   bash exploration/scripts/test/test_gbplanner_patches.sh [<gbplanner_ros git checkout>] [<CUTE's gbplanner_ros.patch>]
# Default checkout: thirdparty/CUTE-Planner's, when setup_workspace.sh has fetched it. It is only read (its HEAD is cloned to a
# temporary folder). Without one the list is still checked and the rest is skipped.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd); setup=$here/setup/setup_workspace.sh; dir=$here/../patches/after_cute
cute=$here/../thirdparty/CUTE-Planner/ros1
gb=${1:-$cute/thirdparty/gbplanner_ros}; first=${2:-$cute/patches/gbplanner_ros.patch}
fail=0
declare -A file
while read -r var name; do file[$var]=$name; done < \
  <(sed -nE 's|^ *(gb_[a-z]+)="\$patches/after_cute/([^"]+)".*|\1 \2|p' "$setup")
mapfile -t order < <(sed -nE 's/^ *gb_apply "\$(gb_[a-z]+)".*/\1/p' "$setup")
mapfile -t undo < <(sed -nE 's/^ *git -C "\$gb" apply --directory=ros1 --reverse "\$(gb_[a-z]+)".*/\1/p' "$setup")
want=$(sed -n '/^ *want="/,/sha256sum/p' "$setup")
# every patch file is in setup_workspace.sh: applied, in the stamp, and taken off in the reverse order
diff <(LC_ALL=C ls "$dir") <(for v in "${order[@]}"; do echo "${file[$v]}"; done | LC_ALL=C sort) ||
  { echo "FAIL: patches/after_cute/ and the patches setup_workspace.sh applies differ"; fail=1; }
for v in "${order[@]}"; do grep -q "\"\$$v\"" <<< "$want" || { echo "FAIL: ${file[$v]} is not in setup_workspace.sh's stamp"; fail=1; }; done
diff <(printf '%s\n' "${order[@]}" | tac) <(printf '%s\n' "${undo[@]}") ||
  { echo "FAIL: setup_workspace.sh does not take the patches off in the reverse order"; fail=1; }
last=${order[-1]}
grep -qE "^ *git -C \"\\\$gb\" apply --directory=ros1 --reverse --check \"\\\$$last\" 2>/dev/null; then" "$setup" ||
  { echo "FAIL: setup_workspace.sh's already-applied check does not ask for the last patch, ${file[$last]}"; fail=1; }
if [[ "$(git -C "$gb" rev-parse --show-toplevel 2>/dev/null)" != "$(cd "$gb" 2>/dev/null && pwd -P)" || ! -f "$first" ]]; then
  echo "skipped: no gbplanner_ros checkout at $gb"
else
  tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT
  git clone -q --shared "$gb" "$tmp/gb"
  try() { git -C "$tmp/gb" apply --directory=ros1 "$@" || { echo "FAIL: git apply $*"; exit 1; }; }
  try "$first"
  before=$(git -C "$tmp/gb" add -A && git -C "$tmp/gb" write-tree)
  for v in "${order[@]}"; do try "$dir/${file[$v]}"; echo "ok: ${file[$v]}"; done
  for v in "${undo[@]}"; do try --reverse "$dir/${file[$v]}"; done
  after=$(git -C "$tmp/gb" add -A && git -C "$tmp/gb" write-tree)
  [[ "$before" == "$after" ]] || { echo "FAIL: taking the patches off does not give the tree before"; fail=1; }
fi
[ "$fail" = 0 ] && echo "ok: gbplanner patches"
exit "$fail"
