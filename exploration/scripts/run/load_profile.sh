#!/usr/bin/env bash
# load_profile <file> [<overlay>]: export the settings of a run profile (exploration/configs/<name>.env) into this shell.
#   NAME=VALUE           exported as written, whatever the calling environment holds
#   NAME?=VALUE          exported with VALUE only when NAME is unset or empty; else the caller's value is kept (and exported)
#   PROFILE_BASE=<name>  the settings the profile is built on, read after it from the folder of this script's configs/<name>.env:
#                        every name the profile sets itself, by = or ?=, keeps the profile's line. One level, no chains.
#   <overlay>            a second file read before the profile: every name it sets keeps its line, the profile and the base
#                        give the rest. It names no scene, no condition and no base (baselines/methods/<method>.env).
# Other lines must be blank or comments. Values are taken literally up to the end of the line (no quoting, no
# expansion). Returns 2 with a message on a bad line, a name set twice in one file, or a file that is not a run profile
# (no SKID_CONFIG line in it or in its base).
load_profile() {
  local file=$1 over=${2:-} base= configs line n k own=" " f
  configs=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../configs" && pwd) || return 2
  [[ -f "$file" ]] || { echo "run profile not found: $file" >&2; return 2; }
  base=$(sed -n 's/^PROFILE_BASE=//p' "$file")
  if [[ -n "$base" ]]; then
    base=$configs/$base.env
    [[ -f "$base" ]] || { echo "$file: base of the profile not found: $base" >&2; return 2; }
    ! grep -q '^PROFILE_BASE=' "$base" || { echo "$base is a base and has a base itself" >&2; return 2; }
  fi
  grep -q '^SKID_CONFIG=' "$file" ${base:+"$base"} || {
    echo "$file is not a run profile (no SKID_CONFIG= line; a SKID_CONFIG condition file such as skidpp.env is the base of a profile, not one itself)" >&2
    return 2; }
  if [[ -n "$over" ]]; then
    [[ -f "$over" ]] || { echo "overlay of the run profile not found: $over" >&2; return 2; }
    ! grep -qE '^(PROFILE_BASE|SKID_CONFIG|SKID_SCENE|SKID_SIMULATOR)\??=' "$over" || {
      echo "$over is an overlay and names a base, a condition, a scene or a simulator: those are the run profile's" >&2; return 2; }
  fi
  for f in ${over:+"$over"} "$file" ${base:+"$base"}; do
    n=0; local seen=" "
    while IFS= read -r line || [[ -n "$line" ]]; do
      n=$((n + 1))
      if [[ "$line" == PROFILE_BASE=* ]]; then
        :
      elif [[ "$line" =~ ^([A-Z][A-Z0-9_]*)(\??)=(.*)$ ]]; then
        k=${BASH_REMATCH[1]}
        [[ "$seen" != *" $k "* ]] || { echo "$f:$n: $k is set twice" >&2; return 2; }
        seen+="$k "
        [[ "$own" != *" $k "* ]] || continue   # the profile's own line stands
        if [[ -n "${BASH_REMATCH[2]}" && -n "${!k:-}" ]]; then
          export "$k"
        else
          export "$k=${BASH_REMATCH[3]}"
        fi
      elif [[ ! "$line" =~ ^[[:space:]]*(#.*)?$ ]]; then
        echo "$f:$n: not NAME=VALUE, NAME?=VALUE or a comment: $line" >&2; return 2
      fi
    done < "$f"
    own+=${seen# }
  done
}
