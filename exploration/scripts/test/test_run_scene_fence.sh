#!/bin/bash
# Runs run_scene.sh's scene-fence block alone (no ROS, no ports), and checks that the fence is no way around the
# ground-truth refusal: SKID_SCENE_FENCE is a named option of its own and the gt switches stay refused with it.
H=$(cd "$(dirname "$0")/.." && pwd)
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
check 2 "$BLOCK" SKID_SCENE_FENCE=on SKID_PLANNER=tare
# ... but the baseline TARE, named by the robot's own variable, takes it as its viewpoint boundary
check 0 "$BLOCK" SKID_SCENE_FENCE=on SKID_R1_PLANNER=tare SKID_R2_PLANNER=tare SKID_R3_PLANNER=gbplanner
check 2 "$BLOCK" SKID_SCENE_FENCE=on SKID_R1_PLANNER=tare SKID_R3_PLANNER=gbplanner
check 2 "$BLOCK" SKID_SCENE_FENCE=on SKID_SCENE=mine $P           # no fence polygon for that scene
check 2 "$GT" SKID_SCENE_FENCE=on SKID_MERGE_SERVER=gt
check 2 "$GT" SKID_SCENE_FENCE=on SKID_COOP_FRAMES=gt
check 0 "$GT" SKID_SCENE_FENCE=on
P3="SKID_R1_PLANNER=cute SKID_R2_PLANNER=gbplanner SKID_R3_PLANNER=gbplanner"
check 0 "$BLOCK" SKID_SCENE_FENCE=on SKID_COOP_REGION_FENCE=on $P3   # the region agreement knows the same area
check 2 "$BLOCK" SKID_COOP_REGION_FENCE=on                           # ... and not without it
check 2 "$BLOCK" SKID_SCENE_FENCE=on SKID_COOP_REGION_FENCE=yes $P3
# of the Gazebo scenes only campus switches it on, both parts together; the others are closed
for f in campus_basic:off,off campus:on,on mine:off,off indoor:off,off tunnel:off,off; do
  got=$(env -i PATH="$PATH" bash -c "source '$H/run/load_profile.sh'; load_profile '$H/../configs/${f%:*}.env'; echo \${SKID_SCENE_FENCE:-off},\${SKID_COOP_REGION_FENCE:-off}")
  [ "$got" = "${f#*:}" ] && echo "ok: ${f%:*} fence $got" || { echo "FAIL: ${f%:*} fence $got"; fail=1; }
done
# the region agreement of the campus gets the area the planners keep to
python3 - "$H/../envs/gazebo/ros1/config/scene_fence.yaml" <<'PY' || fail=1
import sys, yaml
c = yaml.safe_load(open(sys.argv[1])); ok = c['fence_area'] == c['keep_in']
print('ok: one area' if ok else 'FAIL: fence_area is not keep_in'); sys.exit(not ok)
PY
exit $fail
