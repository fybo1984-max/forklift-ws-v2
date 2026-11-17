# Validity of the dedicated Nav2 control-odometry stream. Nav2 caches the last
# velocity indefinitely, so consumers must gate motion on this separate lease.
uint32 REASON_NONE=0
uint32 REASON_NO_FRESH_FEEDBACK=1
uint32 REASON_INVALID_CHANNEL=2
uint32 REASON_HARDWARE_HEALTH=4
uint32 REASON_LINK_UNAVAILABLE=8
uint32 REASON_STEERING_ENVELOPE=16
uint32 REASON_SPEED_ENVELOPE=32
uint32 REASON_MALFORMED_FEEDBACK=64
uint32 REASON_TF_UNAVAILABLE=128
uint32 REASON_LIFECYCLE_INACTIVE=256
uint32 REASON_RUNTIME_FAULT=512

std_msgs/Header header
bool valid
uint32 reason_mask
uint64 source_feedback_revision
uint64 source_health_revision
uint64 status_revision
