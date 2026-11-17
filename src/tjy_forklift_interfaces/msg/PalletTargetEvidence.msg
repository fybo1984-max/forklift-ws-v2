# Geometry supplied by the sole insertion evidence fusion, never a motion permit.
# Pose is in base_frame at pose_source_stamp. The publisher must revoke on hold,
# source expiry, action change or contradiction; repeated source stamps do not renew.
std_msgs/Header header
builtin_interfaces/Time pose_source_stamp
uint64 mission_epoch
uint64 mission_revision
uint64 action_token
uint8 INSERT=1
uint8 WITHDRAW=2
uint8 maneuver
geometry_msgs/Pose2D face
bool valid
