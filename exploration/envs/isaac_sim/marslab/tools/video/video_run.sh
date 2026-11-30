# video_run.sh PLANNER TAG [SIM_S]: one rover on Main Crater with a bystander camera (10 Hz sim), an overhead camera
# (5 Hz sim) and a bag (travel map, elevation maps, path, GT, odom, clock) for the 3-view overlay video.
# The bystander camera is added to config/scenes/main_crater/marslab.yaml only for this run. Results -> /data/Hogyun/overlay/TAG.
PL=${1:?planner gbplanner|cute}; TAG=${2:?tag}; SIM=${3:-600}
cd "$(dirname "$0")/../.."; source scripts/env.sh
restore(){ git checkout -- config/scenes/main_crater/marslab.yaml; docker exec $JAZZY_CT python3 /ws/exploration/envs/isaac_sim/marslab/scripts/make_marslab_configs.py >/dev/null 2>&1; }
trap restore EXIT
cat >> config/scenes/main_crater/marslab.yaml <<"Y"
# TEMPORARY (overlay video): bystander camera 10 m behind-left of the rover, 5 m up, looking at it.
rover:
  sensors:
    cameras:
      - name: spectator
        local_translation: [-9.0, 4.0, 5.0]
        local_orientation_rpy_deg: [0.0, 25.0, -24.0]
        resolution: [960, 540]
        focal_length_mm: 18.0
        horizontal_fov_deg: 70.0
        clipping_range: [0.3, 500.0]
        depth_output: false
        depth_sensor: {enabled: false, min_distance_m: 0.3, max_distance_m: 500.0, noise_mean: 0.0, noise_sigma: 0.0}
Y
docker exec $JAZZY_CT python3 /ws/exploration/envs/isaac_sim/marslab/scripts/make_marslab_configs.py >/dev/null 2>&1
echo "spectator in config: $(grep -c spectator thirdparty/MarsLab/configs/config_headless_main_crater.yaml)"
export MARSLAB_TOPCAM=40,-15,200,90,1280,720
R=runs/video/$TAG; O=/ws/exploration/envs/isaac_sim/marslab/$R; rm -rf $R; mkdir -p $R; touch $R/.start
( until grep -q "Wheel parking brake engaged" runs/marslab.log 2>/dev/null && [ runs/marslab.log -nt $R/.start ]; do sleep 10; done
  X="docker exec -d --user $(id -u):$(id -g) -e HOME=/ws/exploration/envs/isaac_sim/marslab/runs/home-$(id -u)/jazzy $JAZZY_CT bash -c"
  E="source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
  $X "$E; python3 /ws/exploration/envs/isaac_sim/marslab/tools/video/specrec.py $O 10 rover > $O/specrec.log 2>&1"
  $X "$E; python3 /ws/exploration/envs/isaac_sim/marslab/tools/video/toprec.py $O/top 5 > $O/toprec.log 2>&1"
  $X "$E; ros2 bag record -s mcap -o $O/bag --topics /travel_map /elevation_map /height_mapping/local/map /gbplanner_path /rover/GT_Trajectory /odom /clock > $O/bag.log 2>&1" ) &
echo "== $TAG ($PL) start $(date +%H:%M)"
export FLEET=1 SKID=0 PLANNER=$PL TRAVEL=heuristic SCENE=main_crater
scripts/run.sh > $R/run.log 2>&1 && scripts/explore.sh $TAG $SIM > $R/explore.log 2>&1; tail -3 $R/explore.log; scripts/stop.sh > /dev/null 2>&1
docker exec $JAZZY_CT pkill -f "[s]pecrec.py"; docker exec $JAZZY_CT pkill -f "[t]oprec.py"; docker exec $JAZZY_CT pkill -INT -f "[r]os2 bag record"; sleep 5
mkdir -p /data/Hogyun/overlay/$TAG && cp -r $R/. runs/explore_${TAG}_* /data/Hogyun/overlay/$TAG/
echo "VIDEO_DONE $TAG $(date +%H:%M)"
