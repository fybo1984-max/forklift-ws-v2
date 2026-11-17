# Mission publishes this receipt only after coordinating the sole CAN owner's
# ControlAuthority acknowledgement. No docking process may publish authority.
uint8 AUTHORITY_NAVIGATION=1
uint8 AUTHORITY_DOCKING=2
uint8 AUTHORITY_FORK_HEIGHT=3

uint8 STATE_WAITING_OWNER=1
uint8 STATE_GRANTED=2
uint8 STATE_OPERATIONAL_HOLD=3
uint8 STATE_MANUAL_REVIEW_HOLD=4
uint8 STATE_PERSISTENT_FAULT_HOLD=5
uint8 STATE_COMPLETED=6

std_msgs/Header header
uint64 mission_epoch
# Echo of the exact parent TransferLoad dispatch identity.
uint64 transfer_token
uint64 action_token
uint64 request_revision
# Epoch acknowledged by the sole CAN owner; distinct from mission_epoch.
uint64 owner_authority_epoch
# Mission-local grant identity bound to this exact request and owner epoch.
uint64 authority_token
# Revisions must be newer than the request floors before STATE_GRANTED. Receipt
# time, not this ROS stamp, is the consumer-side freshness authority.
uint64 owner_feedback_revision
uint64 owner_health_revision
uint64 grant_revision
# 只有Mission已将同一任务/父动作/子动作的InsertionInProgress原子落盘后
# 才为true；INSERT child在此之前不得获得运动许可。
bool insertion_persistence_confirmed
uint8 authority
uint8 state
bool dispatch_permitted
bool replay_blocked
string detail
