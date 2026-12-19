#!/usr/bin/env bash
set -euo pipefail

repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
tag=${1:-sparolab/skid-slam-run13:20261219}

docker build \
  --build-arg KISS_IMU_COMMIT=d76083be402f817951c57f57711e64ee39bbc7b5 \
  --build-arg HOLISTIC_FUSION_COMMIT=6e2b3a8841d022552f83cfa90149ff2044645723 \
  -f "$repo/docker/Dockerfile.run13" \
  -t "$tag" \
  "$repo"

echo "Built $tag"
