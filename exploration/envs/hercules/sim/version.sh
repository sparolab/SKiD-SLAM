#!/bin/bash
# version.sh (launch.sh --version): prints the VERSION file that build.sh wrote and whether this folder and the built library still belong to it.
# Exit 0: they do. 21: no build, or it does not match.
set -u; S=$(cd "$(dirname "$(readlink -f "$0")")" && pwd); . "$S/env.sh"
[ -s "$H/VERSION" ] || { echo "no finished build in $H: run build.sh"; exit 21; }
cat "$H/VERSION"; r=0
[ "$(version_field patches_sha256)" = "$(patches_sha)" ] && echo "patches: as built" || { echo "patches: CHANGED since the build, run build.sh"; r=21; }
[ -r "$LIB" ] && [ "$(version_field library_sha256)" = "$(sha "$LIB")" ] && echo "library: as built" || { echo "library: missing or CHANGED since the build, run build.sh"; r=21; }
[ "$(version_field sources_sha256)" = "$(sources_sha)" ] && echo "python sources: as at the build" || echo "python sources: changed since the build (they are not compiled; the start uses the present ones)"
exit $r
