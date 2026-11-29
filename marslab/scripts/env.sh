# Shared settings. The SKiD-SLAM++ repository root is mounted at /ws in every container; this environment
# (marslab/) is /ws/marslab. Shared components (SKiD-SLAM, thirdparty/{SOLiD,CUTE_planner,GSAT_Traversability,
# sparo-kiss-icp}) are taken from the repository root.
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROOT="$(cd "$WS/.." && pwd)"
: "${ISAAC_IMAGE:=nvcr.io/nvidia/isaac-sim:5.1.0}"
: "${JAZZY_IMAGE:=ros:jazzy-ros-base}"
: "${NOETIC_IMAGE:=osrf/ros:noetic-desktop}"   # legacy_ros1 only
: "${ROS_DOMAIN_ID:=73}"                       # ROS 2 domain of MarsLab and the planner
: "${ROS1_PORT:=11511}"                        # legacy_ros1 only
ISAAC_CT=${ISAAC_CT:-marslab-isaac}
JAZZY_CT=${JAZZY_CT:-marslab-jazzy}
NOETIC_CT=${NOETIC_CT:-marslab-noetic}
# PLANNER=gbplanner (default, ros2/ in port_ws) or cute (../thirdparty/CUTE_planner in cute_ws).
PLANNER=${PLANNER:-gbplanner}
case "$PLANNER" in
  gbplanner) PLANNER_WS=/ws/marslab/port_ws; PLANNER_LAUNCH=/ws/marslab/launch/gbplanner_marslab.launch.py ;;
  cute) PLANNER_WS=/ws/marslab/cute_ws; PLANNER_LAUNCH=/ws/marslab/launch/cute_marslab.launch.py ;;
  *) echo "PLANNER must be gbplanner or cute" >&2; exit 2 ;;
esac
ROS2_ENV="export ROS_DOMAIN_ID=$ROS_DOMAIN_ID; source /opt/ros/jazzy/setup.bash; source /ws/marslab/odom_ws/install/setup.bash; source /ws/marslab/skid_ws/install/setup.bash; source /ws/marslab/gsat_ws/install/setup.bash; source $PLANNER_WS/install/setup.bash"
ROS1_ENV="export ROS_MASTER_URI=http://127.0.0.1:$ROS1_PORT ROS_IP=127.0.0.1; source /ws/marslab/catkin_ws/devel/setup.bash"
ISAAC_ROS2_ENV="export ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=rmw_fastrtps_cpp LD_LIBRARY_PATH=/isaac-sim/exts/isaacsim.ros2.bridge/jazzy/lib"
# Run a Python file with Isaac Sim's Python and its bundled ROS 2 Jazzy rclpy.
isaac_py_cmd() { echo "$ISAAC_ROS2_ENV; /isaac-sim/python.sh -c \"import sys; sys.argv=['$1','${2:-}']; sys.path.insert(0,'/isaac-sim/exts/isaacsim.ros2.bridge/jazzy/rclpy'); exec(open('$1').read())\""; }
