# Aggregated motion gate. Any stale message is a hold at the CAN owner.
std_msgs/Header header
bool motion_permitted
bool stationary_feedback_fresh
bool stationary
uint32 hard_hold_mask
uint64 gate_revision
