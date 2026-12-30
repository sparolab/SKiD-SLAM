#!/usr/bin/env bash
# tbai_env.sh ENV_DIR CONFIG_YAML COMMAND [ARGS...]
# Runs one command in the tbai environment (exploration/scripts/setup/setup_tbai.sh) against our ROS master. The environment
# has its own ROS (conda), so nothing of the caller's ROS environment is passed on except the master and the
# address this host is reached by.
env_dir=$1 config=$2
shift 2
[ -f "$env_dir/activate.sh" ] || { echo "tbai_env.sh: no tbai environment in $env_dir (run exploration/scripts/setup/setup_tbai.sh, or set SKID_TBAI_ENV)" >&2; exit 2; }
exec env -i HOME="$env_dir/home" PATH=/usr/bin:/bin LANG=C.UTF-8 ROS_MASTER_URI="$ROS_MASTER_URI" \
  ${ROS_IP:+ROS_IP="$ROS_IP"} ${ROS_HOSTNAME:+ROS_HOSTNAME="$ROS_HOSTNAME"} ${ROS_LOG_DIR:+ROS_LOG_DIR="$ROS_LOG_DIR"} \
  TBAI_GLOBAL_CONFIG_PATH="$config" TBAI_CACHE_DIR="$env_dir/home/tbai_cache" ROSCONSOLE_STDOUT_LINE_BUFFERED=1 \
  bash -c 'source "$0/activate.sh" && exec stdbuf -oL -eL "$@"' "$env_dir" "$@"
