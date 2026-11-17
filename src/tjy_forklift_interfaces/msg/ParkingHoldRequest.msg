# Stop-only request consumed by the sole CAN owner. There is deliberately no
# release command; recovery requires the owner's existing reviewed authority path.
std_msgs/Header header
bool hold_requested
uint64 request_revision
string<=256 reason
