# Shared settings for the MARE environment (envs/unreal/mare). MARE's own scripts run Unreal and the GNC stack in
# Docker; this folder only wires them together for SKiD-SLAM++.
ENV_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROOT="$(cd "$ENV_DIR/../../../.." && pwd)"
TP="$ENV_DIR/thirdparty"
MARE="$TP/MARE-Lunar-Simulator"
GNC="$TP/GNC-Moon-Simulator"
MARE_SH="$MARE/docker/linux/mare.sh"
export MARE_SUITE="$TP"   # what mare.sh sets; its compose file needs it
# The GNC-Moon-Simulator services needed by SKiD-SLAM++: rover base (/cmd_vel in, /odom + TF out), sim clock,
# lidar, IMU, static TF. GNC_EXTRA adds more (e.g. "mission_control_dashboard component_stereo_depth").
GNC_SERVICES="zenoh_router component_rover_leo_raph component_sim_clock component_lidar component_imu component_robot_description ${GNC_EXTRA:-}"
: "${LEVEL:=/Game/Lunar_Terrain_Raph}"
: "${FLEET:=1}"   # rovers; 2..FLEET are spawned next to the level's rover (scripts/run.sh)   # /Game/Lunar_Terrain_Raph, /Game/Lunar_Terrain_Yutu, /Game/Lunar_Terrain_Raph_MuJoCo
# LiDAR pattern set before Play (unreal/lidar_config.py): HFOV VFOV HSAMPLES CHANNELS RATE_HZ MAX_RANGE FOLLOW.
# The rover Blueprint's own pattern is a 320 x 240 camera-like window at 1 Hz; LIDAR=stock keeps it.
: "${LIDAR:=360 60 1024 128 10 100 keep}"
# The plugins are built with MuJoCo (see setup.sh), so every Unreal command runs with it.
export MUJOCO=1
# SKiD-SLAM++ side: a ROS 2 Jazzy container with the repository root at /ws (this folder is /ws/exploration/envs/unreal/mare), on
# rmw_zenoh like GNC (its router, zenoh_router, listens on TCP 7447; ROS domain 0).
: "${JAZZY_IMAGE:=ros:jazzy-ros-base}"
JAZZY_CT=${JAZZY_CT:-mare-jazzy}
ROS2_ENV="export RMW_IMPLEMENTATION=rmw_zenoh_cpp ROS_DOMAIN_ID=0; source /opt/ros/jazzy/setup.bash; source /ws/exploration/envs/unreal/mare/skid_ws/install/setup.bash"
mkdir -p "$ENV_DIR/runs"
