# kroc branch, one rover, CUTE + heuristic travel map on Main Crater (600 sim s). RViz (kroc layout) runs on a
# virtual display (Xvfb :99, 1920x1080) in the Jazzy container and is screen-recorded at 10 fps; a bag (travel map,
# path, GT, odom, clock) is recorded too. Results copied to /data/Hogyun/kroc/<TAG>/.
TAG=${1:-kroc_single}; SIM=${2:-600}
cd "$(dirname "$0")/../.."
source scripts/env.sh
R=runs/video/$TAG; O=/ws/exploration/envs/isaac_sim/marslab/$R; rm -rf $R; mkdir -p $R; touch $R/.start
X="docker exec -d --user $(id -u):$(id -g) -e HOME=/ws/exploration/envs/isaac_sim/marslab/runs/home-$(id -u)/jazzy $JAZZY_CT bash -c"
( until grep -q "Wheel parking brake engaged" runs/marslab.log 2>/dev/null && [ runs/marslab.log -nt $R/.start ]; do sleep 5; done
  $X "source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=rmw_fastrtps_cpp; ros2 bag record -s mcap -o $O/bag --topics /travel_map /gbplanner_path /rover/GT_Trajectory /odom /clock > $O/bag.log 2>&1"
  until grep -q "starting automatic exploration" $R/explore.log 2>/dev/null; do sleep 5; done
  $X "Xvfb :99 -screen 0 1920x1080x24 -nolisten tcp > $O/xvfb.log 2>&1"; sleep 3
  $X "source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=$ROS_DOMAIN_ID DISPLAY=:99 LIBGL_ALWAYS_SOFTWARE=1 QT_X11_NO_MITSHM=1; rviz2 -d /ws/exploration/envs/isaac_sim/marslab/config/rviz/marslab.rviz --ros-args -p use_sim_time:=true > $O/rviz.log 2>&1"
  sleep 15; date +%s.%N > $R/rec_start_wall.txt
  $X "ffmpeg -y -loglevel error -f x11grab -framerate 10 -video_size 1920x1080 -i :99 -c:v libx264 -preset veryfast -crf 23 -pix_fmt yuv420p $O/rviz_screen.mp4 > $O/ffmpeg.log 2>&1" ) &
echo "== $TAG start $(date +%H:%M)"
export FLEET=1 SKID=0 PLANNER=cute TRAVEL=heuristic SCENE=main_crater
scripts/run.sh > $R/run.log 2>&1 && scripts/explore.sh $TAG $SIM > $R/explore.log 2>&1; tail -3 $R/explore.log; scripts/stop.sh > /dev/null 2>&1
docker exec $JAZZY_CT pkill -INT -f "[f]fmpeg -y -loglevel error -f x11grab"; sleep 5; docker exec $JAZZY_CT pkill -INT -f "[r]os2 bag record"; sleep 3
docker exec $JAZZY_CT pkill -f "[r]viz2"; docker exec $JAZZY_CT pkill -f "[X]vfb :99"
mkdir -p /data/Hogyun/kroc/$TAG && cp -r $R/. runs/explore_${TAG}_* /data/Hogyun/kroc/$TAG/
echo "KROC_DONE $(date +%H:%M)"
