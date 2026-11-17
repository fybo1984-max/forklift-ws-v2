# Identity-bound D435i geometry for one active PrecisionDock approach. This
# type deliberately cannot carry fork contact, insertion, lift, or load state;
# those physical facts must come from the sole dual-CAN owner's feedback path.
std_msgs/Header header
uint64 mission_epoch
uint64 action_token
uint64 binding_revision
uint64 source_observation_revision
float64 longitudinal_error_m
float64 lateral_error_m
float64 heading_error_rad
bool valid
string status_detail
