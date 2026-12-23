#!/usr/bin/env bash
# configs/campus_flow.env is configs/campus.env plus the switches of the designed flow, and nothing else (no ROS).
#   bash exploration/scripts/test_flow_profile.sh
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd); c=$here/../configs
want="SKID_AERIAL_BELOW_BAND_CLIMB?=on
SKID_AERIAL_INFLIGHT_HEIGHT?=on
SKID_COOP_AUCTION_MIN_GAP_S?=60
SKID_COOP_FREE_LOCAL?=on
SKID_COOP_IDLE_GAP?=on
SKID_COOP_KEEP_TARGET?=on
SKID_COOP_RELEASE_ON_ARRIVAL?=on
SKID_COOP_TARGET_LOCAL?=on
SKID_COOP_TARGET_STRICT?=on
SKID_DRONE_GROUND_CAP_STALE?=on
SKID_GB_BOUND_XY?=150
SKID_INTRA_NATURAL?=on
SKID_INTRA_ODOM_CONSISTENCY?=on
SKID_MEET_MATE_PROXIMITY_M?=30
SKID_MEET_MATE_REGISTER?=on
SKID_R2_MAX_SPEED?=0.5
SKID_R2_RELEVEL?=on"
settings() { grep -E '^[A-Z][A-Z0-9_]*\??=' "$1" | sort; }
got=$(comm -13 <(settings "$c/campus.env") <(settings "$c/campus_flow.env"))
gone=$(comm -23 <(settings "$c/campus.env") <(settings "$c/campus_flow.env") | sed -E 's/\??=.*//')
fail=0
[[ "$got" == "$want" ]] || { echo "FAIL: campus_flow.env differs from campus.env in other settings than the flow's:"; diff <(echo "$want") <(echo "$got") || true; fail=1; }
# every line that left campus.env is one the flow profile sets itself
for k in $gone; do grep -qE "^$k\??=" <<< "$want" || { echo "FAIL: $k of campus.env is missing in campus_flow.env"; fail=1; }; done
source "$here/load_profile.sh"
( for k in $(sed -E 's/\??=.*//' <<< "$want"); do unset "$k"; done
  load_profile "$c/campus_flow.env" >/dev/null
  [[ $SKID_COOP_RELEASE_ON_ARRIVAL == on && $SKID_GB_BOUND_XY == 150 && $SKID_MEET == periodic ]] ) || { echo "FAIL: load_profile campus_flow.env"; fail=1; }
[ "$fail" = 0 ] && echo "ok: flow profile"
exit "$fail"
