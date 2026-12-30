# Sourced by docker/run.sh and scripts/run_hercules_host.sh: passes settings given on the host on to the run in the container,
# as in: SKID_MATCHER=inlier bash docker/run.sh campus
#   host_settings KNOWN_OPTIONS.txt   fills the array pass with -e NAME=VALUE for docker exec and prints each setting.
#                                     Folders and programs of the host are not passed on.
host_settings() {
  pass=(); local k v
  while IFS='=' read -r k v; do
    case "$k" in SKID_OUTPUTS|SKID_ASSETS_DIR|SKID_WS|SKID_DATA|SKID_GPUS|SKID_JOBS|SKID_IMAGE|SKID_PULL|SKID_BUILDER|SKID_CONTAINER|SKID_USER|SKID_KISS_PYDEPS|*_PYTHON|*_PYTHONPATH|*_ENV) continue ;; esac
    if grep -qxF "$k" "$1"; then pass+=(-e "$k=$v"); echo "setting of this run: $k=$v"
    else echo "$k is not a setting of a run (exploration/configs/known_options.txt), not passed on" >&2; fi
  done < <(env | grep -E '^SKID_[A-Z0-9_]+=' | LC_ALL=C sort)
}
#   host_names   sets SKID_USER (default: your user number) and the default names made with it. People who share one account
#                each set their own SKID_USER.
host_names() {
  SKID_USER=${SKID_USER:-$(id -u)}; [[ "$SKID_USER" =~ ^[A-Za-z0-9][A-Za-z0-9_.-]*$ ]] || { echo "SKID_USER=$SKID_USER: letters, digits, _ . - only" >&2; return 2; }
  gazebo_name=${SKID_CONTAINER:-skid-exploration-$SKID_USER}                          # the Gazebo scenes and the shell
  hercules_name=${SKID_CONTAINER:-skid}-hercules; [[ -n "${SKID_CONTAINER:-}" ]] || hercules_name=skid-hercules-$SKID_USER   # town and city have a container of their own
  outputs_volume=skid-exploration-outputs-$SKID_USER
}
# yours NAME: whose container is it?  0 of this person, 1 of another one, 2 not known (no owner label)
yours() { local o; o=$(docker inspect -f '{{index .Config.Labels "skid.user"}}' "$1" 2> /dev/null || true); [[ -n "$o" && "$o" != "<no value>" ]] || return 2; [[ "$o" == "$SKID_USER" ]]; }
