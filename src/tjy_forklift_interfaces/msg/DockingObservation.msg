# Token-bound precision observation. Errors are expressed in base_footprint:
# metres for translation and radians for REP-103 yaw. Receipt time, not this
# stamp, determines freshness in the docking runtime.
std_msgs/Header header
uint64 mission_epoch
uint64 action_token
uint64 observation_revision
float64 longitudinal_error_m
float64 lateral_or_center_error_m
float64 heading_or_yaw_error_rad
bool fork_contact
bool fork_inserted
bool feedback_consistent
