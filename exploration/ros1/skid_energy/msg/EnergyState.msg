std_msgs/Header header

uint8 EXPLORING=0
uint8 RETURNING_TO_CHARGER=1
uint8 DOCKING=2
uint8 CHARGING=3
uint8 RESUMING_EXPLORATION=4
uint8 CRITICAL_STOP=5
uint8 MISSION_FINISHED=6

string robot_id
float64 soc
float64 terminal_voltage_v
float64 remaining_energy_wh
float64 reserve_to_nearest_charger_wh
float64 active_path_energy_wh
float64 predicted_end_soc
bool return_required
bool charging
bool critical
string active_charger_id
uint8 mission_mode
string mission_mode_name
# map_state_preserved is the integration contract: the energy layer did not
# clear/restart TARE state. The separate verified bit prevents this from being
# mistaken for a runtime snapshot comparison of every upstream map component.
bool map_state_preserved
bool map_state_preservation_verified
bool accept_new_exploration_targets
bool release_unfinished_tasks
bool request_plan_repair
bool request_full_reallocation

# Per-robot assignment snapshot. Consumers should act on unfinished IDs only
# when release_unfinished_tasks/request_plan_repair is active; publishing the
# generation in every mode makes stale observations detectable.
bool assignment_initialized
uint64 assignment_generation
string[] unfinished_cell_ids
string[] unfinished_viewpoint_ids
string[] unfinished_task_ids

# Persistent audit record for the most recent successful source-side relay
# acknowledgement. The acknowledgement does not mutate the named target.
bool last_relay_ack_valid
string last_relay_target_robot_id
uint64 last_relay_source_generation
uint64 last_relay_resulting_generation
string[] last_relay_cell_ids
string[] last_relay_viewpoint_ids
string[] last_relay_task_ids
