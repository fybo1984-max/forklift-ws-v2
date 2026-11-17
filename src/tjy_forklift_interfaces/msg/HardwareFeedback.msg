# Decoded measurements and health from the sole dual-PCAN owner.
uint8 LINK_UNKNOWN=0
uint8 LINK_ERROR_ACTIVE=1
uint8 LINK_ERROR_WARNING=2
uint8 LINK_ERROR_PASSIVE=3
uint8 LINK_BUS_OFF=4
uint8 LINK_STOPPED=5
uint8 AUTHORITY_NONE=0
uint8 AUTHORITY_NAVIGATION=1
uint8 AUTHORITY_DOCKING=2
uint8 AUTHORITY_FORK_HEIGHT=3

std_msgs/Header header
# This is an acknowledgement from the sole CAN owner, not a repeated mission
# request. Intent producers must wait for this exact epoch before publishing.
bool authority_ack_valid
uint8 accepted_authority
uint64 accepted_authority_epoch
bool traction_valid
float64 traction_speed_mps
bool steering_valid
int32 steering_encoder_raw
float64 steering_angle_rad
bool fork_height_valid
float64 fork_height_m
bool controller_fault_valid
uint16 controller_fault_code
uint8 drive_lift_link_state
uint8 steering_link_state
uint64[3] drive_lift_counters
uint64[3] steering_counters
uint32 persistent_health_reasons
uint32 transient_health_reasons
uint32 transient_stale_feedback_mask
uint32 persistent_stale_feedback_mask
uint64 feedback_revision
uint64 health_revision
