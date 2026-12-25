#!/usr/bin/env bash
# Fine-tune H1's walking policy (finetune/) in its own container, on one GPU:
#   GPU=2 ISAACLAB=<Isaac Lab v2.3.2 checkout> ./h1_finetune.sh setup      container, Python packages (0.4 GB download)
#   ./h1_finetune.sh check                              per-robot gravity (free fall), joint order, observations
#   ./h1_finetune.sh train SEED [ITERATIONS] [ROBOTS]   -> runs/finetune/seed<SEED>/model_*.pt, train.log
#   ./h1_finetune.sh stop
# Needs policies/h1_rough.pt (./h1_policy.sh), and MarsLab's setup for the image and the containers' names. ACCEPT_EULA=Y after reading the Isaac Sim licence.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; source "$HERE/../../envs/isaac_sim/marslab/scripts/env.sh"; cd "$HERE"
CT=${TRAIN_CT:-skidsharp-h1train}; D=/ws/exploration/sharp/humanoid
run() { docker exec -e GIT_PYTHON_REFRESH=quiet -e PIP_CONSTRAINT=${PIP_CONSTRAINT:-} -e OMP_NUM_THREADS=4 -e PYTHONDONTWRITEBYTECODE=1 -w $D "$CT" bash -c '
  L=/lab/source; export PYTHONPATH=$L/isaaclab:$L/isaaclab_assets:$L/isaaclab_tasks:$L/isaaclab_rl; exec /isaac-sim/python.sh "$@"' bash "$@"; }
# Isaac Sim's bundled packages share files by links: put back the files that pip removed with an old version.
restore() {
  local gone; gone=$(docker exec "$CT" bash -c 'find /isaac-sim -xtype l -exec readlink -m {} + | sort -u')
  [ -z "$gone" ] || docker run --rm -i --entrypoint tar "$ISAAC_IMAGE" -c -C / -T - <<< "$(sed 's#^/##' <<< "$gone")" | docker exec -i "$CT" tar -x -C /
  [ -z "$(docker exec "$CT" find /isaac-sim -xtype l)" ] || { echo "Isaac Sim's packages are damaged: remove the container $CT and run setup again" >&2; return 1; }
}
case "${1:-}" in
setup)
  [ -f "${ISAACLAB:?set ISAACLAB to an Isaac Lab v2.3.2 checkout}/source/isaaclab/setup.py" ] || { echo "No Isaac Lab in $ISAACLAB" >&2; exit 1; }
  docker ps -a --format '{{.Names}}' | grep -qx "$CT" || docker run -d --init --name "$CT" --gpus "device=${GPU:?set GPU}" --shm-size 8g \
    --entrypoint bash --user 0:0 -e ACCEPT_EULA="${ACCEPT_EULA:?set ACCEPT_EULA=Y after reading the Isaac Sim licence}" -e PRIVACY_CONSENT=Y \
    -v "$ROOT":/ws -v "$(realpath "$ISAACLAB")":/lab:ro "$ISAAC_IMAGE" -lc 'sleep infinity'
  docker start "$CT" >/dev/null
  restore
  P=(rsl-rl-lib==3.1.2 tensordict==0.10.0 'onnx>=1.18' prettytable==3.3.0 toml hidapi==0.14.0.post2 gymnasium==1.2.1 trimesh 'pyglet<2' transformers==4.57.6
     einops warp-lang==1.8.1 pillow==11.3.0 starlette==0.49.1 flatdict==4.0.1 'numpy<2' 'protobuf>=4.25.8,!=5.26.0' hydra-core h5py tensorboard
     moviepy numba 'packaging<26')
  # flatdict's setup.py needs pkg_resources; Isaac Sim's own PyTorch must stay (pip then finds no other to download).
  docker exec "$CT" bash -c 'printf "setuptools<80\ntorch==2.7.0+cu128\ntorchvision==0.22.0+cu128\n" > /tmp/build.txt'
  # Stop if pip wants another PyTorch after all.
  export PIP_CONSTRAINT=/tmp/build.txt
  if ! plan=$(run -m pip install --dry-run "${P[@]}" 2>&1); then echo "$plan" >&2; exit 1; fi
  if grep "Would install" <<< "$plan" | grep -E " (torch|nvidia-cublas.*)-[0-9]"; then echo "pip would replace PyTorch: not installed" >&2; exit 1; fi
  run -m pip install -q "${P[@]}"
  restore ;;
check) docker start "$CT" >/dev/null; run finetune/train.py --check 2>&1 | grep -E "CHECK|Error|error:|Traceback" ;;
train)
  docker start "$CT" >/dev/null
  o=runs/finetune/seed${2:?seed}; [ ! -e "$o" ] || { echo "$o exists" >&2; exit 1; }
  mkdir -p "$o"; s=0
  run finetune/train.py --out $D/$o --resume $D/policies/h1_rough.pt --seed "$2" --iterations "${3:-1500}" --num_envs "${4:-4096}" > "$o/train.log" 2>&1 || s=$?
  docker exec "$CT" chown -R "$(id -u):$(id -g)" $D/runs/finetune
  tail -30 "$o/train.log"; exit $s ;;
stop) docker stop -t 5 "$CT" ;;
*) sed -n 2,8p "$0"; exit 2 ;;
esac
