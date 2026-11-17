# Dynamic context for conservative OLEI envelope selection. Receipt time, not
# this stamp, determines freshness. Missing/stale UNKNOWN values select both
# travel ends and the loaded footprint; they never weaken protection.
uint8 DIRECTION_UNKNOWN=0
uint8 DIRECTION_STATIONARY=1
uint8 DIRECTION_FORWARD=2
uint8 DIRECTION_REVERSE=3
uint8 LOAD_UNKNOWN=0
uint8 LOAD_EMPTY=1
uint8 LOAD_LOADED=2

uint32 SOURCE_FAULT_NONE=0
uint32 SOURCE_FAULT_AUTHORITY=1
uint32 SOURCE_FAULT_INTENT=2
uint32 SOURCE_FAULT_LOAD_STATE=4
uint32 SOURCE_FAULT_CLOCK=8
uint32 SOURCE_FAULT_INTERNAL=2147483648

std_msgs/Header header
uint8 direction
uint8 load_state
# Missing or stale inputs remain valid but select UNKNOWN. A malformed,
# conflicting or regressed source sets source_valid=false and a nonzero fault
# mask so the safety gate enters an immediate persistent hold.
bool source_valid
uint32 source_fault_mask
# Increment only when effective direction, load state or source validity changes.
uint64 context_revision
