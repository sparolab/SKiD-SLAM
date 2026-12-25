#!/usr/bin/env bash
# Stop MARE (Unreal) and the GNC services.
source "$(dirname "$0")/env.sh"
docker ps -q --filter label=com.docker.compose.project=mare-unreal | xargs -r docker stop -t 20 >/dev/null
( cd "$GNC" && docker compose down )
docker ps -aq --filter name=^gnc-rover | xargs -r docker rm -f >/dev/null   # GNC nodes of rovers 2..FLEET
docker exec "$JAZZY_CT" bash -c "pkill -INT -f '[f]astlio_mapping|[r]obot.launch.py|mare/[n]odes/'" 2>/dev/null || true
