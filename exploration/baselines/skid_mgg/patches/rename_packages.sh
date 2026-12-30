#!/usr/bin/env bash
# rename_packages.sh TREE NAME...: give the catkin packages NAME of an upstream tree the prefix mgg_, so that they
# build in one workspace beside GBPlanner 3's packages of the same names (kdtree, planner_common, planner_msgs,
# adaptive_obb, ...). Renamed: package.xml names and dependencies, CMake project names, find_package(<name>) and
# <name>_INCLUDE_DIRS / _LIBRARIES, include folders (include/<name> -> include/mgg_<name>) and #include lines, C++
# message namespaces (<name>::), message fields of type <name>/<Msg>. Not renamed: ROS topic and service names (e.g.
# planner_control_interface/std_srvs/stop) and the C library type kdtree. Used to make the rename part of
# MGGPlanner.patch, pci_general.patch and adaptive_obb_ros.patch from the pinned commits (the rest of each patch is our
# change to the code); run on a clean checkout.
set -euo pipefail
tree=$1; shift
cd "$tree"
mapfile -t files < <(git ls-files -- '*package.xml' '*CMakeLists.txt' '*.h' '*.hpp' '*.c' '*.cpp' '*.msg' '*.srv' '*.action')
for name in "$@"; do
  for f in "${files[@]}"; do
    case "$f" in
      *package.xml)
        sed -i -E "s#<(name|depend|build_depend|exec_depend|run_depend|build_export_depend)>$name</#<\1>mgg_$name</#g" "$f" ;;
      *CMakeLists.txt)
        sed -i -E "s#project\($name\)#project(mgg_$name)#; s#find_package\($name([ )])#find_package(mgg_$name\1#g; s#\\\$\{$name(_INCLUDE_DIRS|_LIBRARIES)\}#\${mgg_$name\1}#g" "$f" ;;
      *.msg|*.srv|*.action)
        sed -i -E "s#(^|[^A-Za-z0-9_])$name/#\1mgg_$name/#g" "$f" ;;
      *)
        sed -i -E "s#(\#include *[<\"])$name/#\1mgg_$name/#; s#(^|[^A-Za-z0-9_])$name::#\1mgg_$name::#g" "$f" ;;
    esac
  done
done
for name in "$@"; do
  for inc in $(git ls-files | grep -E "(^|/)include/$name/" | sed -E "s#(^|.*/)include/$name/.*#\1include#" | sort -u); do
    git mv "$inc/$name" "$inc/mgg_$name"
  done
done
