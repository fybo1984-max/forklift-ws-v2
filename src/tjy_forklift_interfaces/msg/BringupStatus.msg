uint8 ACTION_WAIT_FOR_EVIDENCE=0
uint8 ACTION_CONFIGURE=1
uint8 ACTION_ACTIVATE=2
uint8 ACTION_READY=3
uint8 ACTION_PERSISTENT_HOLD=4
uint8 MODULE_NONE=255

std_msgs/Header header
uint8 action
uint8 module
uint32 issue_mask
bool live_mission_ready
# This field is permanently false. Bringup readiness is not actuator authority.
bool motion_authorized
bool transition_pending
bool transition_dispatched
uint64 evidence_revision_floor
uint64 status_revision
string detail
