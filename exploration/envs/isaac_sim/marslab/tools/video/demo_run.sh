# demo_run.sh SCENE TAG [SIM_S]: README demo recording. One rover with CUTE on SCENE, a third-person camera fixed to the
# chassis (added to config/scenes/SCENE/marslab.yaml for this run only, 10 Hz sim) and a bag (travel map, path, GT,
# odom, clock). Results -> /data/Hogyun/demo/TAG. Containers from ISAAC_CT / JAZZY_CT (env) or config/run.yaml.
SCENE=${1:?scene}; TAG=${2:?tag}; SIM=${3:-600}
export FLEET=1 SKID=0 PLANNER=cute TRAVEL=heuristic ODOMETRY=${ODOMETRY:-gt} SCENE
cd "$(dirname "$0")/../.."; source scripts/env.sh
[ "${SCENE_FROM_ENV:-$SCENE}" = "$SCENE" ] || exit 1
Y=config/scenes/$SCENE/marslab.yaml
restore(){ git checkout -- $Y; docker exec $JAZZY_CT python3 /ws/exploration/envs/isaac_sim/marslab/scripts/make_marslab_configs.py >/dev/null 2>&1; }
trap restore EXIT
# SPAWN_XY="x, y" / SPAWN_YAW=rad: another start (the spawn block of the scene file, this run only)
[ -n "${SPAWN_XY:-}" ] && sed -i "s/^    xy: .*/    xy: [$SPAWN_XY]/" $Y
[ -n "${SPAWN_YAW:-}" ] && sed -i "s/^    orientation_rpy: .*/    orientation_rpy: [0.0, 0.0, $SPAWN_YAW]/" $Y
# the camera goes into the rover section (main_crater has none: open one)
grep -q "^rover:" $Y || echo "rover:" >> $Y
cat >> $Y <<"C"
# TEMPORARY (demo video): third-person camera 9 m behind-left of the rover, 5 m up, looking at it.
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
C
# TEMPORARY (demo video): the scenes' dawn sun (3.5 deg, east) glares into the camera; a higher sun (SUN_EL, deg) dimmed (SUN_SCALE)
cat >> $Y <<C
mars_env:
  sun_elevation_deg: ${SUN_EL:-30}
rendering:
  sun_intensity_scale: ${SUN_SCALE:-3.5}   # 30 is tuned for the dawn sun (3.5 deg); a high sun is ~20x brighter
C
docker exec $JAZZY_CT python3 /ws/exploration/envs/isaac_sim/marslab/scripts/make_marslab_configs.py >/dev/null 2>&1
python3 -c "import yaml,sys; c=yaml.safe_load(open('thirdparty/MarsLab/configs/config_headless_${SCENE}.yaml')); print('camera:', [k['name'] for k in c['rover']['sensors']['cameras']], 'spawn:', c['rover'].get('spawn', {}).get('xy'), 'scene:', c['scene'], 'sun:', c['mars_env']['sun_elevation_deg'])" || exit 1
R=runs/video/$TAG; O=/ws/exploration/envs/isaac_sim/marslab/$R; rm -rf $R; mkdir -p $R; touch $R/.start
( until grep -q "Wheel parking brake engaged" runs/marslab.log 2>/dev/null && [ runs/marslab.log -nt $R/.start ]; do sleep 10; done
  X="docker exec -d --user $(id -u):$(id -g) -e HOME=/ws/exploration/envs/isaac_sim/marslab/runs/home-$(id -u)/jazzy $JAZZY_CT bash -c"
  E="source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
  $X "$E; python3 /ws/exploration/envs/isaac_sim/marslab/tools/video/specrec.py $O 10 rover > $O/specrec.log 2>&1"
  # the planner topics exist only once exploration has started: record them explicitly from then on
  until grep -q "starting automatic exploration" $R/explore.log 2>/dev/null; do [ -f $R/.done ] && exit; sleep 5; done; sleep 5
  $X "$E; ros2 bag record -s mcap -o $O/bag /travel_map /gbplanner_path /rover/GT_Trajectory /odom /clock /vis/best_planning_paths /vis/ref_path /vis/planning_global_path > $O/bag.log 2>&1" ) &
echo "== $TAG ($SCENE) start $(date +%H:%M)"
scripts/run.sh > $R/run.log 2>&1 && scripts/explore.sh $TAG $SIM > $R/explore.log 2>&1; touch $R/.done; tail -3 $R/explore.log; scripts/stop.sh > /dev/null 2>&1
docker exec $JAZZY_CT pkill -f "[s]pecrec.py"; docker exec $JAZZY_CT pkill -INT -f "[r]os2 bag record"; sleep 5
mkdir -p /data/Hogyun/demo/$TAG && cp -r $R/. runs/explore_${TAG}_* /data/Hogyun/demo/$TAG/
echo "DEMO_DONE $TAG $(date +%H:%M)"
