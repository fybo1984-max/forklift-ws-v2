# Observation-only D435i pallet front-face geometry. This message is not
# evidence of fork contact, insertion, load state, or permission to move.
std_msgs/Header header
uint64 observation_revision
float64 longitudinal_m
float64 lateral_m
float64 yaw_rad
uint32 input_points
uint32 dominant_blue_points
uint32 sampled_lateral_bins
uint32 inlier_lateral_bins
uint32 plane_points
float64 visible_width_m
float64 residual_std_m
bool valid
string status_detail
