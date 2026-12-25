# Shared settings for the MARE environment (envs/unreal/mare). MARE's own scripts run Unreal and the GNC stack in
# Docker; this folder only wires them together for SKiD-SLAM#.
ENV_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROOT="$(cd "$ENV_DIR/../../../.." && pwd)"
TP="$ENV_DIR/thirdparty"
MARE="$TP/MARE-Lunar-Simulator"
GNC="$TP/GNC-Moon-Simulator"
MARE_SH="$MARE/docker/linux/mare.sh"
export MARE_SUITE="$TP"   # what mare.sh sets; its compose file needs it
# Run options: config/run.yaml < the file in $CONFIG < environment variables (../../../sharp/fleet/config.py), and the
# robot's model / eval entries (config/robots/$ROBOT.yaml) as ROBOT_MODEL_* / ROBOT_EVAL_*.
_cfg="$(python3 "$ENV_DIR/../../../sharp/fleet/config.py" shell "$ENV_DIR")" || exit 1
eval "$_cfg"
# The robot picks the Unreal level (one rover per level) and GNC's rover type (rover params, URDF/TF); LEVEL still
# overrides the level (e.g. /Game/Lunar_Terrain_Raph_MuJoCo).
: "${LEVEL:=$ROBOT_MODEL_LEVEL}"
export GNC_ROVER="$ROBOT_MODEL_GNC_ROVER"
# The fleet, robot 1 first. Humanoids (model.humanoid in the robot file) walk on MuJoCo in the rover's level and have no
# GNC nodes.
IFS=, read -ra MEMBERS <<< "$FLEET_ROBOTS"
MEMBER_TYPES="$(python3 -c "import sys; sys.path.insert(0, sys.argv[1]); from config import Robot
print(''.join('h' if Robot(sys.argv[2], r).get('model', {}).get('humanoid') else 'r' for r in sys.argv[3:]))" \
  "$ENV_DIR/../../../sharp/fleet" "$ENV_DIR" "${MEMBERS[@]}")"   # one letter per robot: r (rover) or h (humanoid)
# The GNC-Moon-Simulator services needed by SKiD-SLAM#: rover base (/cmd_vel in, /odom + TF out; it drives every
# rover type), sim clock, lidar, IMU, static TF. gnc_extra adds more (e.g. "mission_control_dashboard").
GNC_SERVICES="zenoh_router component_sim_clock $GNC_EXTRA"
[ "${MEMBER_TYPES:0:1}" = h ] || GNC_SERVICES+=" component_rover_leo_raph component_imu component_robot_description"
# Rover lidars: GNC's component_lidar, or nodes/unreal_lidar.py with lidar_pixel_centres.
[ "${MEMBER_TYPES:0:1}" = h ] || [ "$LIDAR_PIXEL_CENTRES" = 1 ] || GNC_SERVICES+=" component_lidar"
# The lidar option (config/run.yaml) is the pattern set before Play (unreal/lidar_config.py): HFOV VFOV HSAMPLES
# CHANNELS RATE_HZ MAX_RANGE FOLLOW; the rover Blueprint's own is a 320 x 240 window at 1 Hz (lidar: stock keeps it).
# The plugins are built with MuJoCo (see setup.sh), so every Unreal command runs with it.
export MUJOCO=1
# SKiD-SLAM# side: a ROS 2 Jazzy container with the repository root at /ws (this folder is /ws/exploration/envs/unreal/mare), on
# rmw_zenoh like GNC (its router, zenoh_router, listens on TCP 7447; ROS domain 0).
: "${JAZZY_IMAGE:=ros:jazzy-ros-base}"
# A lidar cloud (2.6 MB) goes out in 40 fragments. rmw_zenoh drops it when its queue stays full for 50 ms, a short stall on a busy
# machine (seen: 1-3 of 2000 scans per robot with three robots); here it waits up to 0.5 s.
ZQ=transport/link/tx/queue/congestion_control/drop
ROS2_ENV="export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0 ZENOH_CONFIG_OVERRIDE='$ZQ/wait_before_drop=20000;$ZQ/max_wait_before_drop_fragments=500000'; source /opt/ros/jazzy/setup.bash; source /ws/exploration/envs/unreal/mare/skid_ws/install/setup.bash"
mkdir -p "$ENV_DIR/runs"
