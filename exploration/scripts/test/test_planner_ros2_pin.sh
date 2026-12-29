#!/bin/bash
# setup_planner_ros2.sh against what it copies (no ROS, no build, no checkout of the planner):
#   1. the CUTE-Planner commit it asks for is the commit of the submodule exploration/thirdparty/CUTE-Planner in HEAD
#      (the script had stayed on the old commit for a day after the submodule moved);
#   2. its patch order is setup.sh's order of patches/after_cute/ (the ROS 1 series), name for name;
#   3. every name of the order has a file in patches/after_cute_ros2/, and there is no other patch file there.
H=$(cd "$(dirname "$0")" && pwd)
R=$(cd "$H/../../.." && pwd)
S="$H/../setup/setup_planner_ros2.sh"
SETUP="$H/../setup.sh"
fail=0
bash -n "$S" || { echo "FAIL: setup_planner_ros2.sh syntax"; exit 1; }

pin=$(sed -n 's/^at "\$cute" \([0-9a-f]\{40\}\)$/\1/p' "$S")
sub=$(git -C "$R" ls-tree HEAD exploration/thirdparty/CUTE-Planner | awk '$2 == "commit" {print $3}')
if [ -z "$pin" ] || [ -z "$sub" ]; then echo "FAIL: pin '$pin' or submodule commit '$sub' not found"; fail=1
elif [ "$pin" = "$sub" ]; then echo "ok: pin = submodule commit $sub"
else echo "FAIL: setup_planner_ros2.sh asks for $pin, the submodule is at $sub"; fail=1; fi
# the commit named in the script's head and in its messages is the same one
short=${pin:0:7}
grep -q "from CUTE-Planner $short" "$S" || { echo "FAIL: the head of setup_planner_ros2.sh does not name $short"; fail=1; }

ros2=$(sed -n '/^order=(/,/)/p' "$S" | tr -d '()' | sed 's/^order=//' | tr -s ' \n' '\n' | sed '/^$/d')
ros1=$(grep -o 'gb_apply "\$gb_[a-z]*"' "$SETUP" | sed 's/.*"\$\(gb_[a-z]*\)"/\1/' | while read -r v; do
  sed -n "s|^ *$v=\"\\\$patches/after_cute/\\([a-z0-9_]*\\)\\.patch\".*|\\1|p" "$SETUP"; done)
n1=$(wc -l <<< "$ros1"); n2=$(wc -l <<< "$ros2")
if [ "$n1" -lt 19 ]; then echo "FAIL: only $n1 patches read from setup.sh"; fail=1
elif [ "$ros1" = "$ros2" ]; then echo "ok: the order of $n2 patches = setup.sh's"
else echo "FAIL: order differs from setup.sh's (ROS 1 left, ROS 2 right):"; diff <(echo "$ros1") <(echo "$ros2"); fail=1; fi

have=$(cd "$R/exploration/patches/after_cute_ros2" && ls *.patch | sed 's/\.patch$//' | sort)
if [ "$have" = "$(sort <<< "$ros2")" ]; then echo "ok: patches/after_cute_ros2 has these $n2 files and no other"
else echo "FAIL: patches/after_cute_ros2 against the order:"; diff <(echo "$have") <(sort <<< "$ros2"); fail=1; fi

[ "$fail" = 0 ] && echo "PASS" || { echo "FAILED"; exit 1; }
