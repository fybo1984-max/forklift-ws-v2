# Mission selects exactly one intent producer. Receipt time, not this ROS stamp,
# is used by the sole CAN owner for local ordering and freshness decisions.
uint8 AUTHORITY_NONE=0
uint8 AUTHORITY_NAVIGATION=1
uint8 AUTHORITY_DOCKING=2
uint8 AUTHORITY_FORK_HEIGHT=3

std_msgs/Header header
uint8 authority
uint64 epoch
