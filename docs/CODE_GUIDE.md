# 目录、主要代码和算法说明

最后核对：2026-11-17。当前状态见[实施状态](IMPLEMENTATION_STATUS.md)，命令见[操作指南](OPERATIONS.md)。
本文件解释现有实现，不把数学方法称为原创，也无法仅凭源码准确区分哪行由GPT或人编写。

## 1. 顶层目录

| 目录/入口 | 用途、主要文件 |
|---|---|
| `src/` | 10个ROS 2包，C++生产逻辑、接口、launch及包级测试，见下节 |
| `config/` | `vehicle.yaml`车辆/速度/高度/CAN；`sensors.yaml`传感器/TF/过滤；`mission.yaml`地图/站点/任务/Nav2 |
| `tools/` | `config_check.py`离线配置/地图检查；`speed_config.py`联动速度、调用生产解析器并原子写入 |
| `tests/` | `test_phase0.py`工作区契约；`test_speed_config.py`调速/并发提交；`test_manual_pickup_reset.py`人工取货复位边界 |
| `docs/` | 需求、架构、状态、审核、操作与交接；不再追加逐分钟现场历史 |
| `maps/active/` | 核准`.pbstream`、`.yaml/.pgm`和SHA-256清单；定位状态与规划占据图各有用途 |
| `maps/archive/`、`maps/candidates/` | 历史地图和离线建图候选，不能自动替换active |
| `evidence/production_cycle/` | 实车记录、关闭录包、CAN、telemetry、现场包络；旧start/resume脚本仅作证据 |
| `evidence/offline_*/` | 离线回放、原生Nav2夹具、故障复现和审核；不属于生产控制入口 |
| `evidence/release_baselines/` | 可恢复软件基线及校验清单，不能覆盖当前任务快照 |
| `runtime/` | 任务快照和恢复备份，含载荷/占用/不可重放事实，不是可随意清除的缓存 |
| `dependencies/` | `lslidar.repos`固定官方版本、`install/`准入C32依赖 |
| `rviz/` | 可视化配置预留目录，不负责规划/控制 |
| `build/`、`install/`、`log/` | 构建与测试产物、安装程序/配置、构建日志；不作为源码事实来源 |
| `.git/`、`.pytest_cache/` | 版本数据库、可再生测试缓存 |
| `forklift` | Bash统一入口；离线检查/调速/构建与可动车run/keyboard职责不同 |
| `AGENTS.md`、`README.md` | 开发边界和项目入口 |

包内部：`include/<包名>/`为契约/结构，`src/`为实现，`test/`为验证，`launch/`为组装，
`CMakeLists.txt`/`package.xml`为构建/依赖。同名hpp/cpp是声明/实现，不是两套算法。
`*_main.cpp`通常读取配置、构造节点并spin，实际行为应继续追到对应类。

## 2. 十个程序包与主要代码

### tjy_forklift_bringup：生产组装与任务执行

| 文件 | 功能及实现 |
|---|---|
| `launch/minimal_production.launch.py` | 组装传感器、定位、Nav2、Safety及同进程Owner/任务；Owner退出联动关闭图 |
| `minimal_motion_runtime_node_main.cpp` | 预检后持有任务写会话，Owner和任务分线程执行；任务线程不打开CAN |
| `simple_task_plan.cpp` | 从YAML站点和任务事实推导当前Nav2/Pivot/动作目标，不保存平行任务状态 |
| `simple_task_executor.cpp` | 通用动作表、当前token、结果推进；对MissionCycle的边界改变原子落盘 |
| `simple_pre_dock_task_node.cpp` | ROS action、TF、反馈和纯C++动作原语的适配；名称保留历史，实际执行整轮 |
| `production_preflight.cpp`、`live_test_envelope_record.cpp` | 配置/准入/地图/当次现场记录校验，维护恢复附件与任务版本绑定 |
| `keyboard_teleop_core.cpp`、`keyboard_teleop_runner.cpp` | 有死手保护的人工低速控制，复用同一Owner，不能与自动任务并行 |

这里仍有较大的ROS适配文件。后续只有出现明确维护问题才拆分，不恢复另一套任务监督器。

### tjy_forklift_hardware：唯一车辆输出

| 文件组 | 功能及实现 |
|---|---|
| `protocol.cpp`、`command_encoder.cpp` | CAN字段、符号/标定、叉车运动学、舵角/轮速饱和和协议范围 |
| `command_arbiter.cpp`、`can_owner_core.cpp` | 唯一控制身份、序号、意图与Safety仲裁；拒绝旧命令复活 |
| `can_owner_runtime.cpp`、`can_owner_event_loop.cpp`、`can_owner_lifecycle_node.cpp` | 生命周期、反馈与执行循环；运行中保持停车而不因普通hold退出 |
| `can_owner_send_session.cpp`、`drive_lift_group_scheduler.cpp`、`steering_target_scheduler.cpp`、`parking_scheduler.cpp` | 双总线分帧调度、H2 60ms/H0 100ms/间隔3ms、PARK及升降尾帧 |
| `socketcan_transport.cpp`、`owner_lease.cpp` | 双SocketCAN及稳定inode/flock唯一写入者租约，先关socket再释放锁 |
| `feedback_router.cpp`、`health_supervisor.cpp`、`rtnetlink_can_monitor.cpp` | 反馈解码/新鲜度、链路与故障，不根据命令推测真实轮速 |
| `fork_height_controller.cpp`、`set_fork_height_action_runtime.cpp`、`can_owner_set_fork_height_backend.cpp` | 绝对叉高、容差、停泵稳定窗口、已应用帧确认及动作身份释放 |
| `owner_docking_transfer_status_adapter.cpp`、`safety_gate_aggregator.cpp`、`safety_context_adapter.cpp` | Owner物理反馈/装卸证据与Safety输入输出适配，普通PARK不等于反馈无效 |
| `authority_epoch_store.cpp` | 持久控制代高水位、原子更新及损坏/回滚拒绝 |
| `can_interface_setup.cpp`、`can_interface_config_main.cpp`、`role_verifier.cpp`、`candump.cpp` | 接口身份/只听与Owner模式配置、离线双总线角色验证、日志解析 |

同向调速不需要每次PARK；首次Pivot、换向、升降及装卸交接仍有必要停车/回中。
硬件故障、序号冲突和物理证据约束不能用删除检查换取连贯性。

### tjy_forklift_navigation：Nav2与叉车适配

| 文件 | 功能及实现 |
|---|---|
| `launch/navigation_runtime.launch.py` | 从三YAML生成官方Nav2参数，配置Smac/RPP、地图/外廓、平滑和BT |
| `behavior_trees/*.xml.in` | 原生周期重规划、GoalReached交接、等待与清图恢复，不加载通用Spin/BackUp |
| `twist_intent_adapter.cpp` | 标准Twist转意图；按舵驱轮物理上限同比缩放v/w，低速起步量化，不改变曲率 |
| `twist_intent_lifecycle_node.cpp` | 订阅cmd_vel、Owner反馈、C32、Keepout等，更新外廓/发布意图；当前缺持续LocalizationQuality消费 |
| `control_odometry_adapter.cpp`、`control_odometry_lifecycle_node.cpp` | 轮速/舵角换算Twist，Pose取Cartographer TF；不是独立位置积分 |
| `keepout_mask_core.cpp`、`keepout_mask_lifecycle_node.cpp` | 已放托盘及当前待取区域转原生Keepout图，并核对应用回执 |
| `hold_aware_progress_checker.cpp` | Safety保持时暂停Nav2进展计时，避免正常避障等待被误报为控制失败 |
| `navigation_runtime_evidence.cpp`、`navigation_runtime_lifecycle_node.cpp`、`navigation_readiness.cpp` | 现有运行/启动证据；不能代替导航意图每次输出时的持续约束 |

### tjy_forklift_docking：叉车动作原语

| 文件 | 功能及实现 |
|---|---|
| `station_pivot_controller.cpp` | 舵轮到核准端点、低速定轴转向、停车回中；不使用Nav2通用原地旋转 |
| `precision_dock_motion_controller.cpp` | 托盘外纠偏、Hermite曲线、连续观测确认、直线尾段/插抽叉意图和有限接触前重试 |
| `insertion_evidence_fusion.cpp` | 视觉锚点、轮速积分、局部位姿一致性、遮挡交接、实测托盘面缓存 |
| `constrained_retreat_executor.cpp` | 取后/放后直线退离、放货入位及4号倒入；横偏/航向反馈纠偏和距离相关限幅 |
| `precision_observation_identity_binder.cpp` | 将感知几何绑定当前任务/action，拒绝上次目标误用 |
| `docking_action_contract.cpp`、`precision_dock_server_core.cpp` | 纯逻辑目标/反馈/完成契约，不另起整轮业务节点 |
| `docking_task_profile.cpp` | YAML站位/容差转通用取放目标 |

### tjy_forklift_mission：持久任务事实

| 文件 | 功能及实现 |
|---|---|
| `mission_cycle.cpp` | 步骤、载荷、2/3号占用、不可重放边界、完成态和恢复合同 |
| `mission_snapshot_store.cpp` | 格式4，兼容读2/3；临时写入/fsync/rename，任务写会话与维护备份 |
| `mission_runtime_config.cpp` | 类型化任务配置/循环读取，不是高频节点 |
| `mission_initialize_main.cpp` | 新任务、接触前恢复、人工退叉后复位；默认恢复预览、版本核对、互斥、备份和原子提交 |

### tjy_forklift_safety：近场停车

| 文件 | 功能及实现 |
|---|---|
| `olei_scan_adapter.cpp` | 完整RPY外参把scan变到车体，限定自回波掩码，检查源时间 |
| `near_field_guard.cpp` | 空/载外廓、方向停车区、恢复距离迟滞与连续清空 |
| `target_pallet_filter.cpp` | 按动作身份与实测托盘几何限定目标过滤，扣除误差预算；目标外障碍保留 |
| `safety_gate_runtime.cpp`、`safety_gate_lifecycle_node.cpp` | 三雷达、反馈、载荷/方向与过滤汇总为SafetyGate，不生成路径或CAN |
| `safety_readiness.cpp`、`launch/near_field_safety.launch.py` | 近场组件证据与组装 |

### tjy_forklift_sensors：驱动、时序与几何

| 文件组 | 功能及实现 |
|---|---|
| `sensor_config.cpp`、`installed_sensor_configuration.cpp` | 严格解析网络/外参/阈值及安装配置 |
| `c32_self_filter.cpp`、`c32_self_filter_main.cpp` | C32车体/载荷自回波过滤，字段/布局/时间保留 |
| `scan_ground_filter.cpp` | 低倾角RANSAC地面及最小二乘细化，仅scan分支过滤 |
| `h30_yesense_decoder.cpp`、`h30_serial_runtime.cpp`、对应lifecycle/main | 串口分帧、校验、时间/单位、有限队列和健康状态 |
| `h30_imu_conditioner.cpp`、对应main | 核准轴向、偏置/协方差适配，不承担地图定位 |
| `olei_v2_decoder.cpp`、`olei_udp_runtime.cpp`、对应lifecycle/main | UDP来源验证、1800点完整scan拼装、租约、缺包恢复/故障，三雷达隔离 |
| `pointcloud2_xyzrgb.cpp`、`npy_xyzrgb_reader.cpp` | ROS/离线点云布局和大小解析，有限点由下游检测器筛选 |
| `d435i_pallet_detector.cpp`、对应lifecycle/main | 蓝色ROI、横向分箱、近表面分位数、稳健拟合提取托盘面 |
| `d435i_precision_observation_adapter.cpp`、对应lifecycle/main | 面中心/法向转车体纵横/角误差，保留真实观测时效 |
| `static_transform_adapter.cpp`、`static_tf_publisher_main.cpp`、`d435i_tf_adapter.cpp` | 实测外参、optical/link拼接 |
| `d435i_pallet_replay_main.cpp`、`launch/` | 离线识别重放；官方驱动与适配器组装 |

### tjy_forklift_localization：冻结地图定位

| 文件组 | 功能及实现 |
|---|---|
| `config/*.lua.in`、`*.urdf.in` | 从YAML生成Cartographer定位/离线建图配置，优化和匹配由官方组件完成 |
| `launch/frozen_map_localization.launch.py` | 冻结状态与已确认初始种子，跟踪点/车体参考点换算 |
| `launch/offline_mapping_2d.launch.py` | 关闭录包离线建图，输出候选，不自动替换active |
| `map_bundle.cpp` | 地图文件/元数据/SHA-256核验 |
| `ros_localization_adapter.cpp`、`localization_quality_gate.cpp` | 坐标/有限性/真实源时间/新鲜度，旧帧不能续租 |
| `localization_quality_lifecycle_node.cpp`、`localization_runtime_lifecycle_node.cpp`、`localization_runtime_evidence.cpp`、`localization_readiness.cpp` | 质量发布、TF/冻结地图确认和启动证据 |

新鲜不等于准确，重复场景仍会错误匹配。定位Quality的存在不等于下游已持续消费，见已知缺陷。

### tjy_forklift_config 与 tjy_forklift_interfaces

`runtime_config.hpp/.cpp`将vehicle/mission YAML转强类型并校验缺失、范围、互相矛盾值。
`runtime_config_inspect_main.cpp`提供纯离线解析器，调速工具复用；保留的兼容字段不代表旧运行层存在。

Interfaces的`msg/`定义意图、反馈、Safety、几何、定位与任务占用，`action/`定义通用动作契约，
`srv/`定义任务确认。生成的C++/Python类型本身不执行车辆动作。
`PalletTargetEvidence`不是运动许可；`DockingTransferStatus.source_unavailable`区分暂缺与真实矛盾。
旧authority/readiness消息保留兼容，不意味着对应独立节点正在运行。

## 3. 自定义算法的理由与局限

### 3.1 运动学与CAN

车体参考点在固定承载轮轴，舵驱轮位于+x方向有效轴距L处：
`delta = atan(L*w/v)`，`v_wheel = v/cos(delta)`。
倒车符号由负v自然产生，不再手工反转。Pivot到±90°后使用`w = v_wheel*sin(delta)/L`。
舵驱轮达到上限时同比缩放v/w，保持曲率；零速保持PARK，低于已标定牵引死区的非零命令作受限处理。
这让Nav2使用标准Twist，车辆差异集中到一处。它不补偿侧滑和高速动力学。

### 3.2 托盘外Hermite纠偏与精靠确认

在插叉轴计算剩余距离D、轴横偏e和当前航向斜率m，使用三次曲线的起点曲率表达：
`kappa = (4*m/D + 6*e/D²)/(1+m²)^(3/2)`，再`delta = atan(L*kappa)`，限于核准12°。
每个新观测重算；进/退的符号由坐标变换决定，不能在两段代码直接互换。

原因：叉车不能横移，终点既要位置又要航向；纯朝目标点打舵容易到点但方向不正。
空间不足时仅在托盘外允许有限外退，较大轴偏用原有小角度Pivot/直移/Pivot。
观测确认只数不同有效revision，重复控制tick不增加可信度，越过接触边界不允许盲退。

这套局部几何方法适合低速，但不是避障规划器或MPC。单帧超包络会PARK确认，
连续超界才重试；此前固定轮4次、后续成功轮3/1/2次重试，远端入口/观测/慢舵轮配合仍需改善。

当前版本修正了远处提前切直线的问题，连续观测对齐后，还需进入既有30cm尾段或实测舵轮已回中才切换。两轮旧轨迹回放的PARK tick减少，但自动重试结果相同，用户已实车测试并认可总体效果，实际重试次数以各轮记录为准。

### 3.3 受约束直线段与收敛走廊

取货后的实测插入轴用于退离，避免map校正被当成新的直线起点。
放货入位使用map直线，起步与上游交接范围必须兼容。当前横向范围：
`E(remaining) = T + max(0,P-T)*clamp(remaining/length, 0, 1)`，P=14cm，T=5cm。
航向接近3°边界时软限幅纠偏；最终二维位置/航向要求保留。

原因：让7.1cm导航交接偏差有空间收敛，不能用末端5cm条件阻止起步。
24组两站/正负偏差、慢舵轮和0.5秒位姿延迟离线回放及实车7.4cm入口有依据，
不代表任意入口或定位失配都能恢复。

### 3.4 D435i托盘几何

蓝色比例/深度ROI选点，横向分箱取近表面分位数，抑制孔洞后背景；两两斜率中位数剔除外点，
再最小二乘拟合截线，用边缘分位数估计宽度/中心，完整TF变换法向和位置。
复杂度主要为有限箱数B的O(B²)，没有对所有点做两两拟合，不引入GPU识别网络。

适用于已知蓝色塑料托盘。光照、污渍、蓝色背景、多盘和部分遮挡会影响结果，
不足点/宽度/残差校验应保留。合成平面通过不能证明任意实物识别可靠。

### 3.5 插退叉一致性与恢复

先以同一动作身份建立相机/轮速/局部odom零点。实际入盘0.88m另加相机实测安全间距，
约0.30m视觉交接后依赖连续轮速/位姿证据维护托盘面；三者必须在YAML预算内一致。
相机先于对应轮速到达时暂存，等历史覆盖其源时刻后核对，避免把接收顺序当物理矛盾。

当前插叉主段使用独立`insertion_speed_max_mps=0.10`，按实测剩余行程连续降速，最后6cm为0.03m/s。
视觉交接前也复用限长轮速历史，把不同源时刻的行程同步比较；最终完成仍使用原始行程最小值，5cm一致性门限保留。用户已实车测试并认可效果。

局部odom Pose来自Cartographer，Twist来自Owner，因此并非三套独立硬件冗余。
轮滑、定位漂移、遮挡仍是局限，不能替代接触/载荷传感器。
完整插入且新鲜零速后持久保存实测托盘相对面，运输后降叉、静止和新身份成立才用于遮挡抽叉。
同进程暂缺保留累计行程，矛盾锁存；跨重启的部分插叉没有完整行程恢复能力，需要现场复核。

### 3.6 近场迟滞、目标过滤和UDP缺包

Safety按空/载外廓及运动方向筛点，停车区和恢复区不同，连续清空1秒再恢复，减少边界抖动。
目标托盘过滤绑定任务/动作、实测几何、源时间，减去一致性误差预算，目标之外仍停车。
这是假定已批准托盘由货叉正常支撑的局部过滤，不能扩大到任意障碍。

OLEI每圈1800点必须按角索引完整到达才发布。前向缺包丢弃半圈等下一完整圈，
不补无回波、不续最后完整scan的租约；重复/重叠非零索引、协议和时钟矛盾仍锁存。
本次修复只改变缺包恢复，不改停车阈值或Safety迟滞。

### 3.7 C32去地面与道路重规划

车体/载荷自回波限定在测量外廓，地面过滤在扫描分支用三点RANSAC拟合低倾角平面，
经内点中心化最小二乘细化，并在两个PCA方向验证支撑，避免把窄墙拟合成地面。
迭代次数和点数有配置上限，3D输出保留原点记录。

二维投影0.2°在12m处射线间距约4.2cm，配合5cm栅格清除远处残留；原0.5°可能跳过栅格。
Nav2原生1Hz周期规划和完整外廓检查负责道路绕障，近场OLEI不生成全局路。
去地面不是“删掉所有雷达边界”，也不能修正错误定位造成的斜带。

### 3.8 源时间与持久任务

源ROS时间计算测量年龄，再映射steady租约；旧帧/重复revision不续租，无效帧不能用同源时间复活。
这防止接收延迟被伪装为新数据，但不能证明地图匹配绝对正确；导航质量出口目前仍有未修缺口。

任务只在动作/边界变化时原子落盘，不逐tick写磁盘。临时文件同步后rename，父目录同步，
维护预览后核对版本、备份、提交；生产与维护持有同一写会话，避免并发覆盖。
快照保存业务事实，不能在未知物理状态下把步骤退回并重放。

## 4. 合理性与后续修改原则

已有完整循环证明主链可工作；最后固定轮失败说明稳定性还不能交付为“全部完成”。
最有价值的后续工作是对真实停止原因、精靠入口和定位失配做针对性复现，保持单一实现和状态所有者。

不因静态工具建议就改大量按值构造或资源移动代码：大多发生在启动时，对行驶CPU收益很小。
高频计算/队列/rate优化必须有实测依据。旧工程CPU没有同工况基线，不能编造下降比例。
调速步骤和物理上限详见[OPERATIONS.md](OPERATIONS.md)，缺陷与验证范围见[CODE_AUDIT.md](CODE_AUDIT.md)。
