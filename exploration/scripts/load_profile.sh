#!/usr/bin/env bash
# load_profile <file>: export the settings of a run profile (exploration/configs/<name>.env) into this shell.
#   NAME=VALUE    exported as written, whatever the calling environment holds
#   NAME?=VALUE   exported with VALUE only when NAME is unset or empty; else the caller's value is kept (and exported)
# Other lines must be blank or comments. Values are taken literally up to the end of the line (no quoting, no
# expansion). Returns 2 with a message on a bad line or a file that is not a run profile (no SKID_CONFIG line).
load_profile() {
  local file=$1 line n=0 k
  [[ -f "$file" ]] || { echo "run profile not found: $file" >&2; return 2; }
  grep -q '^SKID_CONFIG=' "$file" || {
    echo "$file is not a run profile (no SKID_CONFIG= line; a SKID_CONFIG condition file such as skidpp.env is the base of a profile, not one itself)" >&2
    return 2; }
  while IFS= read -r line || [[ -n "$line" ]]; do
    n=$((n + 1))
    if [[ "$line" =~ ^([A-Z][A-Z0-9_]*)(\??)=(.*)$ ]]; then
      k=${BASH_REMATCH[1]}
      if [[ -n "${BASH_REMATCH[2]}" && -n "${!k:-}" ]]; then
        export "$k"
      else
        export "$k=${BASH_REMATCH[3]}"
      fi
    elif [[ ! "$line" =~ ^[[:space:]]*(#.*)?$ ]]; then
      echo "$file:$n: not NAME=VALUE, NAME?=VALUE or a comment: $line" >&2; return 2
    fi
  done < "$file"
}
