# SI-unit intent only. The sole CAN owner performs arbitration and wire encoding.
uint8 SOURCE_NAVIGATION=1
uint8 SOURCE_DOCKING=2
uint8 SOURCE_FORK_HEIGHT=3
uint8 KIND_PARK=0
uint8 KIND_BASE_MOTION=1
uint8 KIND_STEERING_PREPARATION=2
uint8 KIND_FORK_HEIGHT=3
uint8 KIND_DOCKING_PIVOT=4

std_msgs/Header header
uint8 source
uint64 authority_epoch
uint64 sequence
uint8 kind
float64 linear_x_mps
float64 angular_z_rad_s
# KIND_DOCKING_PIVOT专用：linear_x必须为0，angular_z是车体目标角速度；
# steering_target_rad必须为vehicle.yaml核准的+/-90度。唯一owner先完成H0
# 转向目标，再按几何换算H2牵引，禁止普通Nav2借此请求原地旋转。
float64 steering_target_rad
float64 fork_target_height_m
float64 fork_tolerance_m
