#!/bin/bash
# build_in_container.sh: the part of build.sh that runs in the build container (JOBS = parallel jobs). Not for the host.
set -ex -o pipefail
# --- a caller whose id is not that of the image's user (1000): some build steps change permissions, which only the owner of a file may do. The folders
#     belong to the image's user while the build runs; at its end, also after an error, they go back to the caller, open to the image's user.
OWNER=$(stat -c %u:%g /work/HERCULES)
if [ "${OWNER%:*}" != "$(id -u)" ]; then
  sudo chown -R "$(id -u):$(id -g)" /work/HERCULES /work/vk /work/tools
  trap 'sudo chmod -R a+rwX /work/HERCULES /work/vk /work/tools; sudo chown -R "$OWNER" /work/HERCULES /work/vk /work/tools' EXIT
fi
# --- compilers. The image is Ubuntu 18.04, whose own archive has no clang 12: apt.llvm.org and the toolchain PPA, as in the tested container
sudo apt-get update -q; sudo apt-get install -y -q gnupg wget software-properties-common apt-transport-https ca-certificates
wget -qO - https://apt.llvm.org/llvm-snapshot.gpg.key | sudo apt-key add -
sudo add-apt-repository -y "deb http://apt.llvm.org/bionic/ llvm-toolchain-bionic-12 main"
sudo add-apt-repository -y ppa:ubuntu-toolchain-r/test
# --- HERCULES' own setup and AirLib build. Ubuntu 18.04 has no package vulkan-tools (not needed), so that line is left out of a copy
cd /work/HERCULES
sed -z 's/ \\\n *vulkan-tools//' setup.sh > .setup_no_vulkan_tools.sh; if grep -q vulkan-tools .setup_no_vulkan_tools.sh; then echo 'ERROR: setup.sh is not the expected one'; exit 1; fi
bash .setup_no_vulkan_tools.sh --no-full-poly-car; rm .setup_no_vulkan_tools.sh
sed "s/make -j\"\$(nproc)\"/make -j$JOBS/" build.sh > .build_jobs.sh; bash .build_jobs.sh; rm .build_jobs.sh
rsync -a --delete --exclude src AirLib Unreal/Plugins/AirSim/Source/
# --- plugin and Blocks project
cd Unreal/Environments/Blocks; mkdir -p Plugins
rsync -a --exclude temp --exclude Binaries --exclude Intermediate --exclude Saved --delete ../../Plugins/AirSim Plugins/
~ue4/UnrealEngine/Engine/Build/BatchFiles/Linux/Build.sh BlocksEditor Linux Development -Project=/work/HERCULES/Unreal/Environments/Blocks/Blocks.uproject -MaxParallelActions=$JOBS
# --- Vulkan loader 1.3.283 (the image has 1.1.70)
sudo apt-get install -y -q libx11-dev libxcb1-dev libxrandr-dev libx11-xcb-dev
cd /work/vk
cmake -S Vulkan-Headers -B Vulkan-Headers/build -DCMAKE_INSTALL_PREFIX=/work/vk/headers; cmake --install Vulkan-Headers/build
cmake -S Vulkan-Loader -B Vulkan-Loader/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=/work/vk/headers -DCMAKE_INSTALL_PREFIX=/work/vk/install \
  -DBUILD_TESTS=OFF -DUPDATE_DEPS=OFF -DBUILD_WERROR=OFF -DBUILD_WSI_WAYLAND_SUPPORT=OFF -DBUILD_WSI_DIRECTFB_SUPPORT=OFF
cmake --build Vulkan-Loader/build -j$JOBS; cmake --install Vulkan-Loader/build
# --- Python 3.11 with the packages of requirements.txt (every wheel checked by sha256)
cd /work/tools; export UV_CACHE_DIR=/work/tools/uvcache UV_PYTHON_INSTALL_DIR=/work/tools/py UV_NO_CONFIG=1
uv/uv python install --no-bin 3.11.18; rm -rf venv; uv/uv venv --python 3.11.18 venv
uv/uv pip install --python venv/bin/python --require-hashes --only-binary :all: --extra-index-url https://download.pytorch.org/whl/cpu --index-strategy unsafe-best-match -r requirements.txt
# --- offline checks: compiled from the same headers as the simulator
export PYTHONPATH=/work/hardening PYTHONDONTWRITEBYTECODE=1
venv/bin/python /work/checks/noise_test_offline.py; venv/bin/python /work/checks/gap_test_offline.py
