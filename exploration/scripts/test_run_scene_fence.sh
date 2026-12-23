#!/bin/bash
# Runs run_scene.sh's scene-fence block alone (no ROS, no ports), and checks that the fence is no way around the
# ground-truth refusal: SKID_SCENE_FENCE is a named option of its own and the gt switches stay refused with it.
H=$(cd "$(dirname "$0")" && pwd)
bash -n "$H/run_scene.sh" || { echo "FAIL: run_scene.sh syntax"; exit 1; }
BLOCK=$(sed -n '/^# >>> scene fence/,/^# <<< scene fence/p' "$H/run_scene.sh")
GT=$(sed -n '/^# >>> gt-oracle refusal/,/^# <<< gt-oracle refusal/p' "$H/run_scene.sh")
[ -n "$BLOCK" ] && [ -n "$GT" ] || { echo "FAIL: block not found"; exit 1; }
fail=0
check() {  # expected-rc block env...
  local want=$1 block=$2; shift 2
  env -i "$@" bash -c "$block" 2>/dev/null; local rc=$?
  if [ "$rc" != "$want" ]; then echo "FAIL: $* -> rc $rc, want $want"; fail=1; else echo "ok: $* -> $rc"; fi
}
P="SKID_R1_PLANNER=cute SKID_R2_PLANNER=gbplanner SKID_R3_PLANNER=gbplanner"
check 0 "$BLOCK"
check 0 "$BLOCK" SKID_SCENE_FENCE=off
check 0 "$BLOCK" SKID_SCENE_FENCE=on $P
check 0 "$BLOCK" SKID_SCENE_FENCE=on SKID_PLANNER=gbplanner
check 0 "$BLOCK" SKID_SCENE_FENCE=on SKID_SCENE=campus $P
check 0 "$BLOCK" SKID_SCENE_FENCE=on SKID_ROBOT_COUNT=2 SKID_R1_PLANNER=cute SKID_R2_PLANNER=gbplanner
check 2 "$BLOCK" SKID_SCENE_FENCE=true $P
check 2 "$BLOCK" SKID_SCENE_FENCE=on                                    # TARE robots do not take the fence
check 2 "$BLOCK" SKID_SCENE_FENCE=on SKID_R1_PLANNER=cute SKID_R2_PLANNER=gbplanner SKID_R3_PLANNER=tare
check 2 "$BLOCK" SKID_SCENE_FENCE=on SKID_SCENE=large_mine $P           # no fence polygon for that scene
check 2 "$GT" SKID_SCENE_FENCE=on SKID_MERGE_SERVER=gt
check 2 "$GT" SKID_SCENE_FENCE=on SKID_COOP_FRAMES=gt
check 0 "$GT" SKID_SCENE_FENCE=on
# off is the default in every profile (the launch files read the variable with optenv ... 'off')
for f in "$H"/../configs/*.env; do
  if grep -q '^SKID_SCENE_FENCE?\?=on' "$f"; then echo "FAIL: $(basename "$f") switches the fence on"; fail=1; else echo "ok: $(basename "$f") leaves the fence off"; fi
done
exit $fail
