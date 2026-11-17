# Atomic localization gate output. Consumers must evaluate freshness from local
# steady-clock receipt time and must not reconstruct permission from diagnostics.
std_msgs/Header header
bool motion_permitted
uint32 issue_mask
uint64 revision
