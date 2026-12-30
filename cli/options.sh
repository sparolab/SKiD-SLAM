#!/usr/bin/env bash
# skid options [PATTERN] [--all]     the settings of a run: name, default, meaning
#
#   PATTERN   only the settings whose name or meaning contains it, for example: ./skid options matcher
#   --all     also the settings for developers and the internal ones
#
# Give a setting behind the scene: ./skid run campus SKID_MATCHER=inlier
set -euo pipefail
source "$skid_root/cli/lib/common.sh"
pattern=; all=0
for a in "$@"; do case "$a" in
  -h|--help) usage "${BASH_SOURCE[0]}"; exit 0 ;;
  --all) all=1 ;;
  *) pattern=$a ;;
esac; done
# columns of the table: name, class (user, advanced, internal), default, values, meaning
awk -F'\t' -v all="$all" -v p="${pattern,,}" '
  /^#/ || FNR == 1 { next }
  !all && p == "" && $2 != "user" { next }
  !all && $2 == "internal" { next }
  p != "" && index(tolower($1 " " $5), p) == 0 { next }
  { n++; printf "%s  (%s%s)\n    %s\n", $1, $3 == "" ? "no default" : "default " $3, $4 == "" ? "" : "; " $4, $5 }
  END { if (!n) { print "no setting matches" > "/dev/stderr"; exit 1 } }' "$exploration/configs/options.tsv"
