# Mission持久化的放货占用事实。几何和栅格属于Navigation，本消息不携带多边形。
# 接收方只使用本地接收时间判断新鲜度；task_epoch必须非零，revision允许初始为零。
std_msgs/Header header
uint64 task_epoch
uint64 mission_revision
# Reserve the pickup pallet only while the current mission step is pickup.
# During transport the picked pallet is inside the vehicle's loaded footprint.
# C32 still marks a replenished pallet or any other real obstacle.
bool station_1_pickup_reserved
bool station_2_occupied
bool station_3_occupied
