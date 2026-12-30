# skid_hardware

Robot models and the settings of each platform (Scout, Husky, ANYmal C and D, Go2, drone).

- `urdf/`: robot and sensor models. The ANYmal D's own model is not in the repository; `./skid setup campus` fetches it.
- `config/`: settings by use: `navigation`, `coop`, `art`, [`gbplanner`](config/gbplanner/README.md), and one folder for
  each of `husky`, `anymal_c` and `anymal_d`.
- `launch/`: `anymal_c.launch`, `anymal_d.launch`, `husky.launch` start the robot's body and its controller.
- `scout_ros_imu_sensor`: the Gazebo plugin of the simulated IMU (`SKID_IMU_MODEL`), under its own licence
  (`LICENSE.scout_ros_imu_sensor`, Apache-2.0).

The build needs `generated/anymal_c.urdf`, written by `exploration/scripts/setup/setup_anymal_c.py`. The image build
runs it.

Test of the IMU model (gtest, no simulator):

```bash
./skid shell      # then, inside:
cd /skidpp_ws && catkin build skid_hardware --no-deps --catkin-make-args run_tests && catkin_test_results build/skid_hardware
```
