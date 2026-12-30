#!/bin/bash
# The method overlays (baselines/methods/<method>.env) with the real loader, no ROS: on campus an overlay over the
# scene's profile gives exactly the settings of the method's own profile configs/campus_<method>.env, whatever the
# caller has set; in another scene it changes its own names only and leaves every value of the scene.
#   bash exploration/scripts/test/test_method_overlays.sh
X=$(cd "$(dirname "$0")/../.." && pwd); C=$X/configs; M=$X/baselines/methods; fail=0
is() { if [ "$2" = "$3" ]; then echo "ok: $1"; else echo "FAIL: $1: '$2', want '$3'"; fail=1; fi; }
# the exported environment after load_profile <args>, with the caller's settings given before it
loaded() { local set=$1; shift; env -i $set bash -c 'source "$0"; shift 0; load_profile "$@" >&2 || exit 9; env | grep -v "^\(PWD\|SHLVL\|_\|OLDPWD\)=" | LC_ALL=C sort' "$X/scripts/run/load_profile.sh" "$@" 2>/dev/null; }
rc() { env -i bash -c 'source "$0"; load_profile "$@"' "$X/scripts/run/load_profile.sh" "$@" > /dev/null 2>&1; echo $?; }
CALLERS=("" "SKID_GB_BOUND_XY=100 SKID_SCENE_FENCE=off" "SKID_BASELINE_TEAM_LINK=ideal SKID_MGG_LINK=ideal SKID_HEHA_FRAMES=gt SKID_HEHA_SERVER=robot2"
         "SKID_COOP_REGION_FENCE=on SKID_MEET=on SKID_GB_COOP=on SKID_R1_PLANNER=cute SKID_R2_MAX_SPEED=0.3 SKID_SEED=7 SKID_STOP_S=5")
is "four overlays" "$(ls "$M" | tr '\n' ' ')" "heha.env mgg.env mtare.env muitare.env "
for m in mgg heha mtare muitare; do
  n=0
  for set in "${CALLERS[@]}"; do
    a=$(loaded "$set" "$C/campus_$m.env"); b=$(loaded "$set" "$C/campus.env" "$M/$m.env")
    [ -n "$a" ] && [ "$a" = "$b" ] && n=$((n + 1))
  done
  is "$m: campus.env under the overlay is campus_$m.env, for ${#CALLERS[@]} calling environments" "$n" "${#CALLERS[@]}"
  is "$m: the overlay has no scene value" "$(grep -cE '^SKID_(SCENE|CONFIG|SIMULATOR|R[0-9]_(X|Y|Z|ROLL|PITCH|YAW)|GB_BOUND|ANYMAL_D_SPAWN|DRONE_|SCENE_FENCE)' "$M/$m.env")" 0
  names=$(grep -oE '^[A-Z][A-Z0-9_]*' "$M/$m.env" | LC_ALL=C sort | tr '\n' ' ')
  for scene in mine indoor tunnel; do
    alone=$(loaded "" "$C/$scene.env"); with=$(loaded "" "$C/$scene.env" "$M/$m.env")
    changed=$(LC_ALL=C comm -3 <(echo "$alone") <(echo "$with") | sed 's/^\t//' | cut -d= -f1 | LC_ALL=C sort -u | tr '\n' ' ')
    case " $names " in *" SKID_SCENE "*) bad=1 ;; *) bad=0; for k in $changed; do case " $names " in *" $k "*) ;; *) bad=1 ;; esac; done ;; esac
    is "$m in $scene: only the overlay's own names differ from the scene alone" "$bad" 0
    is "$m in $scene: the scene and its box are the scene's" "$(echo "$with" | grep -E '^SKID_(SCENE|GB_BOUND_XY)=' | tr '\n' ' ')" "$(echo "$alone" | grep -E '^SKID_(SCENE|GB_BOUND_XY)=' | tr '\n' ' ')"
    is "$m in $scene: the method's planner is set" "$(echo "$with" | grep -c "^SKID_R1_PLANNER=$(sed -n 's/^SKID_R1_PLANNER=//p' "$M/$m.env")$")" 1
  done
done
is "no overlay: the profile alone, as before" "$(loaded "" "$C/campus.env" | md5sum)" "$(loaded "" "$C/campus.env" "" | md5sum)"
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
is "an overlay that is not there: refused" "$(rc "$C/mine.env" "$T/missing.env")" 2
for line in SKID_SCENE=mine PROFILE_BASE=flow SKID_CONFIG=skidpp 'SKID_SIMULATOR?=hercules'; do
  printf 'SKID_R1_PLANNER=mgg\n%s\n' "$line" > "$T/o.env"
  is "an overlay with ${line%%=*}: refused" "$(rc "$C/mine.env" "$T/o.env")" 2
done
printf 'SKID_R1_PLANNER=mgg\nSKID_R1_PLANNER=heha\n' > "$T/o.env"; is "an overlay that sets a name twice: refused" "$(rc "$C/mine.env" "$T/o.env")" 2
printf 'SKID_GB_BOUND_XY=7\n' > "$T/o.env"; is "a hard line of the overlay stands over the scene's" "$(loaded "" "$C/mine.env" "$T/o.env" | grep '^SKID_GB_BOUND_XY=')" "SKID_GB_BOUND_XY=7"
printf 'SKID_GB_BOUND_XY?=7\n' > "$T/o.env"; is "a soft line of the overlay gives way to the caller, not to the scene" "$(loaded "SKID_GB_BOUND_XY=9" "$C/mine.env" "$T/o.env" | grep '^SKID_GB_BOUND_XY='; loaded "" "$C/mine.env" "$T/o.env" | grep '^SKID_GB_BOUND_XY=')" "SKID_GB_BOUND_XY=9
SKID_GB_BOUND_XY=7"
[ $fail = 0 ] && echo "ALL OK" || { echo "FAILED"; exit 1; }
