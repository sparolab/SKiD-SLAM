# skid_hardware (ROS 2)

The ROS 2 package `skid_hardware` installs the per-platform settings of the ROS 1 package
(`exploration/envs/common/ros1/skid_hardware/config/`) as `share/skid_hardware/config`, unchanged and read from
the ROS 1 directory at build time. ROS 2 nodes and launch files find them with
`get_package_share_directory('skid_hardware')`. For example, `skid_keyframe`'s `adapter.launch.py` reads
`config/navigation/<platform>.yaml` for the sensor height above the ground.

The files are plain YAML in ROS 1 `rosparam` layout (nested dictionaries, no `ros__parameters` key). A ROS 2 launch
file loads the file with `yaml.safe_load` and passes the values it needs as node parameters. A ROS 1 name such as
`terrainAnalysisExt/terrainUnderVehicle` becomes `terrainAnalysisExt.terrainUnderVehicle`.

## Not ported

These parts need a simulator. Gazebo Classic does not exist on ROS 2 Jazzy, and the simulation layer will move to
gz Harmonic in a later step.

| ROS 1 part | Why it is not here |
| --- | --- |
| `src/scout_ros_imu_sensor.cpp`, `include/skid_hardware/scout_ros_imu_sensor.h` (Gazebo Classic IMU sensor plugin) | Built on the Gazebo Classic sensor and plugin API (`gazebo_dev`, `gazebo_ros`). gz Harmonic has its own IMU system, so this plugin is replaced, not ported. |
| `urdf/*.urdf.xacro` (Scout + OS1-64, ANYmal C, Go1, drone, Husky sensor extras, Ouster and Livox simulation heads, LiDAR IMU) | Their `<gazebo>` tags load Gazebo Classic sensor and model plugins (ray sensors, Livox, the IMU plugin above). They also depend on ROS 1 description packages (`husky_description`, `scout_description`, `livox_laser_simulation`, `velodyne_description`). |
| `launch/anymal_c.launch`, `launch/husky.launch` | They spawn robots in Gazebo Classic and start ROS 1 controllers (CHAMP, `ros_control`, tbai). |
| `generated/` (ANYmal C model from `ros1/tools/setup/setup_anymal_c.py`) | Only the URDF and launch files above use it. |

## Test

`test/test_config_tree.py` (ament_cmake_pytest) checks that the installed `share/skid_hardware/config` has the same
files as the ROS 1 `config/`, with the same contents. It reads the install space, so run it after
`colcon build` (`colcon test --packages-select skid_hardware`).
