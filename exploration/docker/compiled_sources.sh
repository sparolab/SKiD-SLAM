#!/usr/bin/env bash
# compiled_sources.sh REPO   (Dockerfile.noetic, stage wssrc)  Changes REPO in place: leaves only what the build of the workspace reads.
#   gone     version control; every part without a package; in our own packages the files that nothing compiles, unless a CMakeLists.txt names them
#   emptied  those a CMakeLists.txt names (catkin_install_python and add_rostest want them to exist; the devel space links to the real ones)
# Third-party sources, C++, messages, package.xml, setup.py, __init__.py and CMakeLists.txt stay as they are.
set -euo pipefail
cd "${1:?folder}"; [ -f ros1/package.xml ] && [ -d exploration/envs ] || { echo "compiled_sources.sh: $1 is not the repository" >&2; exit 2; }
find . -name .git -prune -exec rm -rf {} +
rm -rf docs docker scripts viewer assets ros2 exploration/{docs,configs,scripts,docker,patches,baselines,evaluation} exploration/envs/hercules/sim
find . -maxdepth 1 -type f -delete; find core exploration -maxdepth 1 -type f ! -name CMakeLists.txt ! -name CATKIN_IGNORE -delete
for d in core ros1 exploration/envs exploration/ros1 exploration/common; do
  find "$d" -type f \( -name '*.py' -o -name '*.sh' -o -name '*.launch' -o -name '*.test' -o -name '*.md' -o -name '*.env' -o -name '*.json' -o -name '*.jsonl' -o -name '*.kfdump' -o -name '*.yaml' -o -name '*.txt' \
    -o -name '*.rviz' -o -name '*.world' -o -name '*.xacro' -o -name '*.patch' -o -name '*.lock' \) ! -name setup.py ! -name __init__.py ! -name CMakeLists.txt -print0
done | while IFS= read -r -d '' f; do
  p=$(dirname "$f"); while [ "$p" != . ] && [ ! -f "$p/CMakeLists.txt" ]; do p=$(dirname "$p"); done
  if [ -f "$p/CMakeLists.txt" ] && grep -qF -- "$(basename "$f")" "$p/CMakeLists.txt"; then : > "$f"; else rm "$f"; fi
done
find core ros1 exploration/envs exploration/ros1 exploration/common -type d -empty -delete
