"""pytest only: the scripts that a *.test file of this folder or one below it starts as a rostest node need the ROS master and the
nodes that file brings up (run them with `rostest <package> <name>.test` or `catkin test <package>`), so a plain
`python3 -m pytest .` here leaves them out instead of failing or hanging on them."""
import glob
import os
import re
import sys

_here = os.path.dirname(os.path.abspath(__file__))
# the package's module and its node files, from this checkout: no workspace has to be sourced for the tests without ROS
sys.path[:0] = [os.path.join(_here, '..', 'src'), os.path.join(_here, '..', 'scripts')] + [
    os.path.join(_here, '..', 'scripts', folder) for folder in ('odometry', 'planner', 'art')]
# a *.test file and the script it starts are in the same folder
collect_ignore = sorted({os.path.relpath(os.path.join(os.path.dirname(test), name), _here)
                         for test in glob.glob(os.path.join(_here, '**', '*.test'), recursive=True)
                         for name in re.findall(r'type="([^"]+\.py)"', open(test).read())
                         if os.path.isfile(os.path.join(os.path.dirname(test), name))})
