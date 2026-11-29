cd "$(dirname "$0")/.."
for tr in heuristic gsat; do
  echo "== mr3_$tr start $(date +%H:%M)"
  env ROS_DOMAIN_ID=74 FLEET=3 SKID=1 PLANNER=cute TRAVEL=$tr SCENE=main_crater bash tools/trial.sh mr3_$tr 600
  mkdir -p /data/Hogyun/multirobot && cp -r runs/trials/mr3_$tr /data/Hogyun/multirobot/
  [ -d runs/skid ] && cp -r runs/skid /data/Hogyun/multirobot/mr3_$tr/skid
  echo "== mr3_$tr done $(date +%H:%M)"
done
echo CHAIN_DONE
