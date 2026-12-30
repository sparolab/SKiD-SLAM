#!/usr/bin/env bash
# The table of settings (configs/options.tsv) has one complete row for every known SKID_* name.
#   bash exploration/scripts/test/test_options_table.sh [table]     another table: to see that the test finds a fault
set -euo pipefail
configs=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../configs" && pwd); table=${1:-$configs/options.tsv}; known=$configs/known_options.txt
fail=0; no() { echo "FAIL: $*"; fail=1; }
[ -s "$table" ] || { no "no table $table"; exit 1; }

[ "$(head -1 "$table")" = $'name\tclass\tdefault\tvalues\tmeaning' ] || no "the first line is not the header name, class, default, values, meaning"
bad=$(LC_ALL=C awk -F'\t' '
  FNR == 1 { next }
  NF != 5 { print "line " FNR ": " NF " fields instead of 5 (" $1 ")"; next }
  $2 !~ /^(user|advanced|internal)$/ { print "line " FNR ": the class of " $1 " is \"" $2 "\", not user, advanced or internal" }
  $5 == "" { print "line " FNR ": " $1 " has no meaning" }
  length($5) > 200 { print "line " FNR ": the meaning of " $1 " is longer than 200 characters" }
  { for (i = 1; i <= 5; i++) if ($i ~ /^ | $|\r/) print "line " FNR ": blank at the edge of field " i " (" $1 ")" }' "$table")
[ -z "$bad" ] || no "$bad"

# the same names as in known_options.txt, each once and in the same order
names=$(mktemp); trap 'rm -f "$names"' EXIT
tail -n +2 "$table" | cut -f1 > "$names"
difference=$(diff <(grep . "$known") "$names") || no "the names are not those of known_options.txt (< known_options.txt, > table):"$'\n'"$difference"

[ "$fail" = 0 ] && echo "ok: table of settings, $(wc -l < "$names") names"
exit "$fail"
