# Observation-only D435i geometry. The future PrecisionDock server binds this
# to mission/action identity and combines it with sole-owner physical status;
# perception must never infer fork contact, insertion, or load state.
std_msgs/Header header
uint64 observation_revision
float64 longitudinal_error_m
float64 lateral_error_m
float64 heading_error_rad
bool valid
string status_detail
