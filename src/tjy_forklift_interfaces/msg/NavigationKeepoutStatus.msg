# Navigation对某一版Mission占用事实的应用回执。ready表示raw costmap更新时间晚于
# 本次mask，当前占用格为lethal且已清除的审核格不再是lethal/unknown；它不授予车辆
# 运动权限，也不能替代owner或安全门。
std_msgs/Header header
uint64 task_epoch
uint64 mission_revision
uint64 mask_revision
bool ready
uint32 issue_mask
