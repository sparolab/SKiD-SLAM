#!/usr/bin/env bash
# Stop the simulation and the SKiD-SLAM++ nodes.
source "$(dirname "$0")/env.sh"
docker exec "$GZ_CT" bash -c "pkill -INT -f '[s]im.launch.py'; sleep 3; pkill -9 -f '[g]zserver'; pkill -9 -f '[s]pawn_entity'" 2>/dev/null || true
docker exec "$JAZZY_CT" bash -c "pkill -INT -f '[f]astlio_mapping|[s]olid_node'" 2>/dev/null || true
