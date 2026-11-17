# Durable mission load state for the sole SafetyContext producer. Receipt time,
# not this stamp, determines freshness. Mission revision may be zero for the
# initial state; task_epoch is always nonzero.
uint8 LOAD_UNKNOWN=0
uint8 LOAD_EMPTY=1
uint8 LOAD_LOADED=2
uint8 OPERATION_UNKNOWN=0
uint8 OPERATION_NAVIGATE=1
uint8 OPERATION_PRECISION_DOCK=2
uint8 OPERATION_PICKUP=3
uint8 OPERATION_DROPOFF=4

std_msgs/Header header
uint64 task_epoch
uint64 mission_revision
uint8 load_state
# 当前持久任务目标。Safety只在station_1 + PICKUP身份新鲜时，排除由
# dock_pose推算出的目标托盘实体轮廓；它不能据此排除旁边障碍或放货区。
uint32 station_id
uint8 operation
