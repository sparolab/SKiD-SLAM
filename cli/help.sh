# SKiD-SLAM++: multi-robot mapping and cooperative exploration.
#
#   ./skid doctor                 is this machine ready?
#   ./skid setup campus           build the image and fetch what the scene needs
#   ./skid run campus --stop 300  run the scene for 300 simulated seconds
#   ./skid eval                   judge the newest run
#
# Commands
#   doctor    what is there and what is missing: Docker, disk, memory, image, downloaded files
#   setup     build an image and fetch the files of a scene; `setup baselines` adds the planners to compare with
#   run       run a scene: campus, mine, indoor, tunnel (Gazebo), town, city (HERCULES)
#   check     compare a run that is going on with the settings of its scene
#   eval      judge a finished run
#   options   list the settings that `run` accepts as NAME=VALUE
#   shell     open a shell: exploration, mapping (ROS 1) or mapping-ros2
#   test      run the tests
#
# ./skid help COMMAND explains one command.
sed -n '1,/^[^#]/p' "${BASH_SOURCE[0]}" | sed -n 's/^# \{0,1\}//p'
: # end of the text
