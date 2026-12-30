# skid_tbai

Runs the ANYmal in Gazebo with the tbai walking controller (`SKID_ANYMAL_CONTROLLER=tbai`).

- Gazebo plugins: `skid_tbai_joint_controller` (joints), `skid_tbai_state` (body state), `skid_tbai_contact` (feet). The
  state comes from the simulator, not from an estimator.
- `scripts/tbai_supervisor.py` (ANYmal C, model predictive control) and `scripts/tbai_supervisor_anymal_d.py` (ANYmal D, learned policy)
  start the controller and pass the commands on. `scripts/twist_log.py` logs the commands (`SKID_TBAI_TWIST_LOG`).
- Started by `anymal_c.launch` and `anymal_d.launch` of [`skid_hardware`](../skid_hardware/README.md).
- tbai itself is installed by `exploration/scripts/setup/setup_tbai.sh`, which the image build runs. Without `tbai_ros_msgs` in the
  workspace this package builds nothing.
- One such robot per ROS master.

Tests, without a simulator; those that need ROS or tbai are skipped where it is missing:

```bash
./skid shell      # then, inside:
python3 -m pytest -p no:cacheprovider exploration/ros1/skid_tbai/test
bash exploration/ros1/skid_tbai/test/tf_guard_ros_check.sh      # with a ROS master of its own
```
