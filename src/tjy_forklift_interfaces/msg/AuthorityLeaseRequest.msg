# Docking requests an authority lease; Mission remains the only publisher of
# ControlAuthority and the only allocator of the sole owner's authority epoch.
uint8 AUTHORITY_NAVIGATION=1
uint8 AUTHORITY_DOCKING=2
uint8 AUTHORITY_FORK_HEIGHT=3

uint8 OP_REQUEST=1
uint8 OP_COMPLETE=2
uint8 OP_HOLD=3

std_msgs/Header header
# Durable parent mission identity. Receipt time, never this ROS stamp, defines
# request freshness and ordering at the Mission process boundary.
uint64 mission_epoch
# Mission-generated identity copied from the exact accepted TransferLoad goal.
# It is distinct from the docking supervisor's internal phase action_token.
uint64 transfer_token
uint64 action_token
# Strictly increasing for every changed request under one mission/action pair.
# An identical revision may be repeated only as an idempotent heartbeat.
uint64 request_revision
# INSERT阶段在任何非零牵引意图前要求Mission先持久化不可重放边界。
bool insertion_persistence_required
uint8 authority
uint8 operation
# A granted irreversible action may not be replayed after lease loss.
bool irreversible_action
string detail
