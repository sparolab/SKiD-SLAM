#!/usr/bin/env bash
# skid test [scripts | eval | core | all] [PATTERN]     run the tests; the exit status is 0 when all pass
#
#   scripts   start scripts, settings and patches (default). PATTERN: only the tests whose name contains it
#   eval      the evaluation programs, the cooperative logic and the merge
#   core      the ROS-free C++ library: builds it with all its tests in a temporary folder, then runs them
#             (needs 10 GB of free memory)
#   all       all three
#
# On the host the tests run in a new container of the exploration image, on the code in that image: after a change,
# commit and ./skid setup --rebuild first. No test starts a simulator.
set -euo pipefail
source "$skid_root/cli/lib/common.sh"
[[ "${1:-}" != -h && "${1:-}" != --help ]] || { usage "${BASH_SOURCE[0]}"; exit 0; }
group=${1:-scripts}; pattern=${2:-}
[[ $in_container == 1 ]] || { host_folders; need_docker; }
root=/opt/skid-slam; [[ $in_container == 0 ]] || root=$skid_root
scripts() { in_stack bash "$root/exploration/scripts/test/run_all.sh" "$pattern"; }
evaluation() {
  local status=0
  in_stack python3 -m pytest -q -p no:cacheprovider "$root/exploration/evaluation/test" "$root/exploration/common/skid_coop/test" || status=1
  # the merge has a Python environment of its own, and each file sets the options it tests: one process per file
  in_stack bash -c 's=0; for f in "$0"/core/commergepp/test_*.py; do echo "$(basename "$f")"; "$SKID_COMMERGEPP_PYTHON" -m pytest -q -p no:cacheprovider "$f" || s=1; done; exit $s' "$root" || status=1
  return $status
}
core() {
  in_stack bash -c 'set -e; b=$(mktemp -d); trap "rm -rf $b" EXIT
    cmake -S "$0/core" -B "$b" -DCMAKE_BUILD_TYPE=Release -DSKID_CORE_BUILD_TESTS=ON -DSKID_COOP_BUILD_TESTS=ON -DSKID_BUILD_MERGE=ON -DSKID_BUILD_INTRA=ON > "$b/cmake.log" || { cat "$b/cmake.log"; exit 1; }
    cmake --build "$b" -j "${SKID_JOBS:-4}"
    # These two groups match whole maps and need up to 10 GB each: one at a time. The others are small
    big="^(DefaultPath|Matching)\\."; status=0
    ctest --test-dir "$b" --output-on-failure -j 1 -R "$big" || status=1
    ctest --test-dir "$b" --output-on-failure -j 2 -E "$big" || status=1; exit $status' "$root"
}
case "$group" in
  scripts) scripts ;; eval) evaluation ;; core) core ;;
  all) status=0; scripts || status=1; evaluation || status=1; core || status=1; exit $status ;;
  *) die "test: unknown group '$group' (scripts, eval, core, all)" ;;
esac
