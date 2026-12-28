"""pytest only: the scripts that a *.test file of this folder starts as a rostest node need the ROS master and the
nodes that file brings up (run them with `rostest <package> <name>.test` or `catkin test <package>`), so a plain
`python3 -m pytest .` here leaves them out instead of failing or hanging on them."""
import glob
import os
import re

_here = os.path.dirname(os.path.abspath(__file__))
collect_ignore = sorted({name for test in glob.glob(os.path.join(_here, '*.test'))
                         for name in re.findall(r'type="([^"]+\.py)"', open(test).read())
                         if os.path.isfile(os.path.join(_here, name))})
