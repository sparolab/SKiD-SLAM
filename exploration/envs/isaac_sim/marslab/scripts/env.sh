# Shared settings. The SKiD-SLAM++ repository root is mounted at /ws in every container; this environment
# (envs/isaac_sim/marslab/) is /ws/exploration/envs/isaac_sim/marslab. Shared components (SKiD-SLAM, thirdparty/{SOLiD,CUTE_planner,GSAT_Traversability,
# sparo-kiss-icp}) are taken from the repository root.
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROOT="$(cd "$WS/../../../.." && pwd)"
ENV_DIR="$WS"
# Run options: config/run.yaml < the file in $CONFIG < environment variables (../../common/config.py), and the
# robot's model / eval entries (config/robots/$ROBOT.yaml) as ROBOT_MODEL_* / ROBOT_EVAL_*.
_cfg="$(python3 "$WS/../../common/config.py" shell "$WS")" || exit 1
eval "$_cfg"
: "${ISAAC_IMAGE:=nvcr.io/nvidia/isaac-sim:5.1.0}"
: "${JAZZY_IMAGE:=ros:jazzy-ros-base}"
# planner: cute (../../../thirdparty/CUTE_planner in cute_ws) or gbplanner (the earlier GBPlanner port, ros2/ in port_ws; kept for comparisons).
case "$PLANNER" in
  gbplanner) PLANNER_WS=/ws/exploration/envs/isaac_sim/marslab/port_ws; PLANNER_LAUNCH=/ws/exploration/envs/isaac_sim/marslab/launch/gbplanner_marslab.launch.py ;;
  cute) PLANNER_WS=/ws/exploration/envs/isaac_sim/marslab/cute_ws; PLANNER_LAUNCH=/ws/exploration/envs/isaac_sim/marslab/launch/cute_marslab.launch.py ;;
  *) echo "PLANNER must be gbplanner or cute" >&2; exit 2 ;;
esac
ROS2_ENV="export ROS_DOMAIN_ID=$ROS_DOMAIN_ID; source /opt/ros/jazzy/setup.bash; source /ws/exploration/envs/isaac_sim/marslab/odom_ws/install/setup.bash; source /ws/exploration/envs/isaac_sim/marslab/skid_ws/install/setup.bash; source /ws/exploration/envs/isaac_sim/marslab/gsat_ws/install/setup.bash; source $PLANNER_WS/install/setup.bash"
ISAAC_ROS2_ENV="export ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=rmw_fastrtps_cpp LD_LIBRARY_PATH=/isaac-sim/exts/isaacsim.ros2.bridge/jazzy/lib"
# Run a Python file with Isaac Sim's Python and its bundled ROS 2 Jazzy rclpy.
isaac_py_cmd() { echo "$ISAAC_ROS2_ENV; /isaac-sim/python.sh -c \"import sys; sys.argv=['$1','${2:-}']; sys.path.insert(0,'/isaac-sim/exts/isaacsim.ros2.bridge/jazzy/rclpy'); exec(open('$1').read())\""; }
