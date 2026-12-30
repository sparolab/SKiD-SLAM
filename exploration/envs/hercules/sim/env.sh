# env.sh: places, names and pinned versions, sourced by launch.sh, preflight.sh, build.sh and checks/run_checks.sh.
# Every variable can be set from outside; nothing here points outside this folder.
export LC_ALL=C
H=${HERC_HOME:-$S/_sim}                    # fetched sources and the build (= /work in the container)
D=${HERC_OUT:-$S/runs}                     # run folders (= /out in the container)
C=${HERC_CONTAINER:-hercules-sim}          # container; launch.sh creates it if it does not exist and removes it again
IMAGE=${HERC_IMAGE:-ghcr.io/epicgames/unreal-engine:dev-slim-5.2.1}
GPU=${HERC_GPU:-0}                         # index as in nvidia-smi
CORES=$(nproc); CPUS=${HERC_CPUS:-$((CORES < 8 ? CORES : 8))}; MEM=${HERC_MEM:-48g}   # limits of the container; the figures in checks/EXPECTED.md were measured with 8 and 48g
export HERC_BIND=${HERC_BIND:-127.0.0.1}      # address the three RPC servers listen on; 0.0.0.0 = reachable from other machines, without a password
MIN_FREE_GB=${HERC_MIN_FREE_GB:-5}         # free disk needed to start
SIM_VERSION=3
IMAGE_TESTED=sha256:0ae63d3dc5d4800702ce09210140bf8a7c06d9780e9be8af8ad29b5c184b94a1
HERCULES_URL=https://github.com/lunarlab-gatech/HERCULES;      HERCULES_COMMIT=ebbcf6edcd8c4b4df5f2f8f01e05e6b84f801251
COSYS_URL=https://github.com/Cosys-Lab/Cosys-AirSim;           COSYS_COMMIT=d5f9527d70bebbabef879740be4f87b47dd8c608
VKH_URL=https://github.com/KhronosGroup/Vulkan-Headers;        VKH_COMMIT=eaa319dade959cb61ed2229c8ea42e307cc8f8b3   # v1.3.283
VKL_URL=https://github.com/KhronosGroup/Vulkan-Loader;         VKL_COMMIT=f0c17604ed4a0420f10a76254ee5d034d5f8bd0e   # v1.3.283
LIB=$H/HERCULES/Unreal/Environments/Blocks/Plugins/AirSim/Binaries/Linux/libUnrealEditor-AirSim.so

sha() { sha256sum "$1" | cut -d' ' -f1; }
patches_sha() { cat "$S"/patches/*.patch | sha256sum | cut -d' ' -f1; }
sources_sha() { (cd "$S/hardening" && cat *.py husky.xml presets/*.json | sha256sum | cut -d' ' -f1); }
version_field() { sed -n "s/^$1=//p" "$H/VERSION" 2>/dev/null; }

# The image's user has the id 1000. A caller with another id owns the folders, so they are opened to that user; only files of the caller are touched.
# Files the simulator writes later belong to id 1000: readable, but to delete _sim use the docker line in README.md. For the build see build_in_container.sh.
open_to_image_user() {
  [ "$(id -u)" != 1000 ] || return 0
  find "$@" ! -type l -user "$(id -u)" -exec chmod a+rwX {} +
}
# make_container NAME: the image with this folder's scripts (read-only), the build and the run folders. setsid: a Ctrl-C in the terminal must not
# end the docker client half way, or a container could appear after the clean-up.
make_container() {
  mkdir -p "$H/hardening" "$H/checks" "$D"
  if [ "$(id -u)" != 1000 ]; then chmod a+rwx "$H" "$D" 2> /dev/null; chmod -R a+rX "$S/hardening" "$S/checks" 2> /dev/null; fi
  setsid --wait docker run -d --init --name "$1" --label "hercules.made_by=$MADE_BY" --network host --gpus "device=$GPU" -e NVIDIA_DRIVER_CAPABILITIES=graphics,compat32,utility,compute,display,video \
    --cpus "$CPUS" --memory "$MEM" -v "$(realpath "$H"):/work" -v "$(realpath "$D"):/out" -v "$S/hardening:/work/hardening:ro" -v "$S/checks:/work/checks:ro" \
    --entrypoint sleep "$IMAGE" infinity > /dev/null
}
# remove_made: the container this very call made. By label, not by name: if two people start at the same moment, the one whose creation fails must not
# remove the other one's container.
MADE_BY=$(hostname)-$$-$(date +%s%N)
remove_made() { docker ps -aq --filter "label=hercules.made_by=$MADE_BY" | xargs -r docker rm -f > /dev/null 2>&1; }
# container_mounts_ok NAME: an existing container must see the same three folders
container_mounts_ok() {
  local m; m=$(docker inspect -f '{{range .Mounts}}{{.Destination}}={{.Source}}{{"\n"}}{{end}}' "$1" 2>/dev/null)
  grep -qxF "/work=$(realpath -m "$H")" <<< "$m" && grep -qxF "/out=$(realpath -m "$D")" <<< "$m" && grep -qxF "/work/hardening=$S/hardening" <<< "$m"
}
