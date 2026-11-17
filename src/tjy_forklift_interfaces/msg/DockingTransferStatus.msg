# Token-bound physical transfer state. The source revision must come from the
# single decoded feedback chain; replayed/reordered state cannot complete a
# later insertion, lift, lower or withdrawal action.
std_msgs/Header header
uint64 mission_epoch
uint64 action_token
uint64 feedback_revision
# A false value is evidence only when its matching known bit is true. The
# verified dual-PCAN protocol does not currently provide contact/insertion, so
# consumers must never interpret their default false values as clearance.
bool fork_contact_known
bool fork_contact
bool fork_inserted_known
bool fork_inserted
# 三重位移证据越过mission.yaml规定的不可盲重放深度后置true。
# 该事实不等于接触或完全插入；它只要求重启/掉线后进入人工复核。
bool insertion_irreversible_known
bool insertion_irreversible
bool lift_moving_known
bool lift_moving
bool target_height_reached_known
bool target_height_reached
# True means that the facts marked known are mutually consistent and came from
# the token-bound sole-owner chain. Unknown facts do not make the known subset
# inconsistent.
bool feedback_consistent

# Explicit absence of a usable sample, not a contradictory physical fact.
# Only the Owner adapter's transient unavailable/stale states may set this.
# Consumers PARK without renewing the last valid physical sample lease.
bool source_unavailable
