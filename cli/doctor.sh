#!/usr/bin/env bash
# skid doctor     is this machine ready? One line for each thing, with the command that brings what is missing
#
# Downloads and changes nothing. Exit status: 0 the campus can be run, 1 something for it is missing.
set -euo pipefail
source "$skid_root/cli/lib/common.sh"
[[ "${1:-}" != -h && "${1:-}" != --help ]] || { usage "${BASH_SOURCE[0]}"; exit 0; }
[[ $# == 0 ]] || die "doctor takes no argument"
if [[ $in_container == 1 ]]; then exec bash "$exploration/scripts/setup/fetch_assets.sh" check; fi
host_folders; bad=0
ok() { printf 'ok       %-20s %s\n' "$1" "$2"; }
missing() { printf 'MISSING  %-20s %s\n' "$1" "$2"; bad=1; }
note() { printf 'note     %-20s %s\n' "$1" "$2"; }

if ! command -v docker > /dev/null; then missing Docker "install it: exploration/docs/GUIDE_install.md"
elif ! docker info > /dev/null 2>&1; then missing Docker "it does not answer this user: start the service, or join the group docker"
else
  ok Docker "$(docker version -f '{{.Server.Version}}')"
  if docker buildx version > /dev/null 2>&1; then ok buildx "there"; else missing buildx "the exploration image needs it (package docker-buildx-plugin)"; fi
  image=$(exploration_image)
  if have_image "$image"; then
    built=$(docker image inspect -f '{{index .Config.Labels "skid.commit"}}' "$image"); head=$(git -C "$skid_root" rev-parse HEAD 2> /dev/null || true)
    ok image "$image"; [[ $built == "$head" ]] || note image "it was built from another commit (${built:0:12}): ./skid setup --rebuild"
  else
    missing image "$image: ./skid setup campus"
    free=$(df --output=avail -BG "$(docker info -f '{{.DockerRootDir}}' 2> /dev/null)" 2> /dev/null | tail -1 | tr -dc 0-9 || true)
    [[ -z "$free" || $free -ge 80 ]] || missing "disk for the image" "$free GB free where Docker stores its images, the build needs 80 GB"
  fi
fi
memory=$(awk '/MemTotal/ {print int($2 / 1048576)}' /proc/meminfo)
if [[ $memory -ge 30 ]]; then ok memory "$memory GB"; else note memory "$memory GB; runs were made on machines with 32 GB and more"; fi
if [[ -s "$SKID_ASSETS_DIR/anymal_d/anymal_d.urdf" ]]; then ok "ANYmal D" "$SKID_ASSETS_DIR"; else missing "ANYmal D" "./skid setup campus"; fi
if [[ -d "$SKID_ASSETS_DIR/gazebo_maps/large_mine_abandoned" ]]; then ok "map of the mine" "$SKID_ASSETS_DIR"; else note "map of the mine" "only for the scene mine: ./skid setup mine"; fi
if version=$(bash "$exploration/envs/hercules/sim/launch.sh" --version 2>&1); then ok HERCULES "$(head -1 <<< "$version")"; else note HERCULES "only for town and city: ./skid setup town"; fi
ok results "$SKID_OUTPUTS"
exit $bad
