std_msgs/Header header
uint64 map_revision
uint32 origin_epoch
builtin_interfaces/Time origin_source_stamp
uint64 goal_id
string state
string reason
geometry_msgs/Point body_position
# Original TARE request and the actual goal may differ when a safe flight
# must hold the current height in areas without a measured ground surface.
geometry_msgs/Point requested_goal
geometry_msgs/Point selected_goal
geometry_msgs/Vector3 body_velocity
uint8 body_state
bool map_ready
bool ground_known
float64 ground_height
float64 ground_confidence
float64 agl
# Same modes as QueryState: 0 unavailable, 1 measured ground, 2 current BODY height.
uint8 height_mode
float64 reference_height
float64 nominal_agl
builtin_interfaces/Time last_scan_stamp
builtin_interfaces/Time arrival_stamp
uint64 integrated_scans
# Planning inputs; last_scan_stamp is the older of the two latest acquisitions.
builtin_interfaces/Time lower_scan_stamp
builtin_interfaces/Time upper_scan_stamp
uint64 lower_integrated_scans
uint64 upper_integrated_scans
# SKID_DRONE_NEARBY_GROUND=on; false: the fields below are empty. ground_known, ground_height and agl speak of the surface
# measured straight below in any case, and that can be a top (the roof of a car). What counts with the switch on is the
# range: the ground it counts from (over a top the ground it stands on; where nothing is measured below, the nearest
# ground within 6 m that the map remembers) and the BODY heights allowed here, in map z. The lowest above the highest
# means that no height is allowed here.
bool nearby_ground
bool range_known
float64 range_ground
float64 lowest_body_height
float64 highest_body_height
bool over_top
# body_state without the height, which comes first there: 1 together with body_state 3 says that only the height is wrong.
uint8 body_volume_state
