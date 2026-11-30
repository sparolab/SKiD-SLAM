# Shared settings for the MARE environment (envs/unreal/mare). MARE's own scripts run Unreal and the GNC stack in
# Docker; this folder only wires them together for SKiD-SLAM++.
ENV_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROOT="$(cd "$ENV_DIR/../../../.." && pwd)"
TP="$ENV_DIR/thirdparty"
MARE="$TP/MARE-Lunar-Simulator"
GNC="$TP/GNC-Moon-Simulator"
MARE_SH="$MARE/docker/linux/mare.sh"
export MARE_SUITE="$TP"   # what mare.sh sets; its compose file needs it
# Run options: config/run.yaml < the file in $CONFIG < environment variables (../../common/config.py), and the
# robot's model / eval entries (config/robots/$ROBOT.yaml) as ROBOT_MODEL_* / ROBOT_EVAL_*.
_cfg="$(python3 "$ENV_DIR/../../common/config.py" shell "$ENV_DIR")" || exit 1
eval "$_cfg"
# The robot picks the Unreal level (one rover per level) and GNC's rover type (rover params, URDF/TF); LEVEL still
# overrides the level (e.g. /Game/Lunar_Terrain_Raph_MuJoCo).
: "${LEVEL:=$ROBOT_MODEL_LEVEL}"
export GNC_ROVER="$ROBOT_MODEL_GNC_ROVER"
# The GNC-Moon-Simulator services needed by SKiD-SLAM++: rover base (/cmd_vel in, /odom + TF out; it drives every
# rover type), sim clock, lidar, IMU, static TF. gnc_extra adds more (e.g. "mission_control_dashboard").
GNC_SERVICES="zenoh_router component_rover_leo_raph component_sim_clock component_lidar component_imu component_robot_description $GNC_EXTRA"
# The lidar option (config/run.yaml) is the pattern set before Play (unreal/lidar_config.py): HFOV VFOV HSAMPLES
# CHANNELS RATE_HZ MAX_RANGE FOLLOW; the rover Blueprint's own is a 320 x 240 window at 1 Hz (lidar: stock keeps it).
# The plugins are built with MuJoCo (see setup.sh), so every Unreal command runs with it.
export MUJOCO=1
# SKiD-SLAM++ side: a ROS 2 Jazzy container with the repository root at /ws (this folder is /ws/exploration/envs/unreal/mare), on
# rmw_zenoh like GNC (its router, zenoh_router, listens on TCP 7447; ROS domain 0).
: "${JAZZY_IMAGE:=ros:jazzy-ros-base}"
ROS2_ENV="export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0; source /opt/ros/jazzy/setup.bash; source /ws/exploration/envs/unreal/mare/skid_ws/install/setup.bash"
mkdir -p "$ENV_DIR/runs"
