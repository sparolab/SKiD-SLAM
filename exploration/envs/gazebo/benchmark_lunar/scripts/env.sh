# Shared settings for benchmark_lunar's lunar world (envs/gazebo/benchmark_lunar). The repository root is mounted at /ws
# in both containers: $GZ_CT (ROS 2 Humble + Gazebo Classic 11, the simulator) and $JAZZY_CT (ROS 2 Jazzy, SKiD-SLAM++).
# Both use Cyclone DDS on ROS_DOMAIN_ID: with Fast DDS, Jazzy participants joining while gzserver started (Humble's Fast
# DDS 2.6: "sequence size exceeds remaining buffer" on their discovery data) left gzserver at 100 % CPU with no /clock.
# Cyclone numbers the participants of a domain on a host and gives up after ~10 by default ("Failed to find a free
# participant index"): a few rover stacks have many more processes, so participant indices are off (CYCLONEDDS_URI).
CYCLONE="export CYCLONEDDS_URI='<CycloneDDS><Domain><Discovery><ParticipantIndex>none</ParticipantIndex></Discovery></Domain></CycloneDDS>'"
ENV_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROOT="$(cd "$ENV_DIR/../../../.." && pwd)"
TP="$ENV_DIR/thirdparty/benchmark_lunar"
# Run options: config/run.yaml < the file in $CONFIG < environment variables (../../common/config.py), and the
# robot's model / eval entries (config/robots/$ROBOT.yaml) as ROBOT_MODEL_* / ROBOT_EVAL_*.
_cfg="$(python3 "$ENV_DIR/../../common/config.py" shell "$ENV_DIR")" || exit 1
eval "$_cfg"
: "${GZ_IMAGE:=skidpp/gazebo:humble}"
: "${JAZZY_IMAGE:=ros:jazzy-ros-base}"
W=/ws/exploration/envs/gazebo/benchmark_lunar
C=/ws/exploration/envs/common
GZ_ENV="$CYCLONE; export ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; source /opt/ros/humble/setup.bash; source $W/gz_ws/install/setup.bash; \
export GAZEBO_MODEL_PATH=$W/thirdparty/benchmark_lunar/scout_v2/scout_gazebo/models:\${GAZEBO_MODEL_PATH:-}"
ROS2_ENV="$CYCLONE; export ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; source /opt/ros/jazzy/setup.bash; source $W/skid_ws/install/setup.bash"
JZ="$CYCLONE; export ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; source /opt/ros/jazzy/setup.bash"   # bare Jazzy CLI
mkdir -p "$ENV_DIR/runs"
