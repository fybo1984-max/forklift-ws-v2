# 叉车V2人工交接手册

交接日期：2026-11-17。接手人先读本文件，再看[实施状态](IMPLEMENTATION_STATUS.md)、
[代码导读](CODE_GUIDE.md)和[操作指南](OPERATIONS.md)。运行参数以三份YAML为准。

## 项目功能

该工程已多次完成`4 → 1取 → 2放 → 1取 → 3放 → 4停车`，支持持久任务、
载荷/占用保存、同进程障碍等待恢复和C32新增障碍路径重规划。
最终3号落点/转向已获现场认可，道路实际速度曾约0.4m/s。

## 交接时现场与软件状态

- 固定版本已通过带障碍和无障碍完整循环，用户已确认现场结果。最近两轮连续成功，用时约14分26秒和15分54秒。
- 车辆已自动返4，20秒零轮速、零升降、双CAN心跳核验通过，随后正常退出，双CAN LISTEN-ONLY。
- 最后快照为格式4，epoch6/revision55，step5/action0，空载，可逆，complete。
- 本轮2/3号各放一盘，下一轮应按现场复位确认新建任务。最新原始记录位于`evidence/production_cycle/cycle_20261117_repeat_after_restart/`。
- 真实快照`runtime/mission_snapshot.yaml`可能由root拥有。不要为了查看而改权限，不手工编辑。
- 软件和任务不是同一份备份；恢复软件不能把旧任务覆盖到当前现场。

最近两轮精靠分别自动重试1次、2次。最新轮5段前向Safety保持均自行恢复，保持期间双CAN心跳连续。再次启动时核对届时的实际场地和任务状态。

当前版本已采用插叉和精靠修正，插叉主段独立设为0.10m/s，末端连续降到0.03m/s；精靠远处有舵角时继续曲线纠偏，进入原直线尾段再回中。行程一致性比较复用轮速历史消除源时间差，半秒定位延迟已纳入闭环回归。用户已实车测试并认可上述修改的效果，之前两轮连续通过的软件保存在文末完整回滚目录。

## 主要技术方案

Cartographer冻结地图定位；Nav2 Smac Hybrid全局规划、RPP跟随和速度平滑；
C32负责地图定位和道路新增障碍，三OLEI负责独立近场停车，D435i识别核准蓝色塑料托盘。
一个简单C++执行器按YAML顺序调用Pivot、精靠、插叉、升降、入位、抽叉、退离及返库。
唯一Owner在同一进程中独占两路PCAN，动作只提交意图。

项目自定义部分主要是叉车运动学/CAN时序、低速精靠几何、遮挡插退叉一致性、Safety目标过滤、
任务持久化与恢复边界。Hermite、RANSAC、分位数、最小二乘是成熟数学方法，不能包装成全新算法。
详细实现和局限见[代码导读](CODE_GUIDE.md)。

## 必须知道的坐标和参数

车体原点为固定承载轮轴地面中心，+X为红色车头，+Y左，+Z上；货叉方向为−X。
map坐标单位米、yaw弧度，正向逆时针。有效轴距0.875911m。

| 项目 | 当前配置/含义 |
|---|---|
| 道路速度 | 空载/载货上限0.40m/s |
| 抽叉/直线退离 | 各0.15m/s |
| 精靠/插叉 | 精靠上限0.08 / 插叉主段0.10、末端0.03m/s（用户已实测认可） |
| 运输叉高 | 绝对离地0.200m，容差0.005m |
| 取放高度 | 绝对离地0.095721m |
| 插入深度 | 实际越过托盘面0.88m，另加安全间距，不能当成总行程 |
| 膨胀半径 | 0.8m，仍保留完整规划外廓和Safety净空 |
| 近场停车/恢复 | 前后0.50/0.60m，侧向0.40/0.50m，清空1秒 |
| 取货最终误差 | 横偏≤3cm，航向严格小于1° |
| 放货入位 | 起步横向14cm逐步收敛至最终5cm，最终航向3° |

3号最终用户认可车体目标`(17.195098, 3.094996, -1.6130757074800566)`；
站外转向/退离点`(17.104224, 0.946918, 同yaw)`，距离2.15m。
“map+X累计14cm、角度绝对值减1°、沿新货叉方向累计3cm”已应用，不要再加一次。
其它站点直接读取`config/mission.yaml → stations`，不要在脚本保留另一套坐标。

## 源码与运行配置的边界

| 位置 | 接手时看什么 |
|---|---|
| `forklift` | 唯一统一命令入口；`check/build/speed/status`为离线或只读，`run/keyboard-teleop`可动车 |
| `config/vehicle.yaml` | 速度、车体、叉高、转向、CAN协议 |
| `config/sensors.yaml` | 雷达/相机/IMU、外参、自回波和去地面 |
| `config/mission.yaml` | 地图、站点、Nav2、任务、误差、恢复 |
| `src/` | 10包；先看生产launch、简单任务、Owner，再追对应责任模块 |
| `runtime/` | 活任务和恢复备份，不是普通缓存，不能清理复位 |
| `evidence/` | 实车/离线记录及回滚软件基线；旧启动脚本仅作证据 |

编译、调参、启动格式都在[操作指南](OPERATIONS.md)。不需要手工改CAN编码来正常调速，
`./forklift speed`会联动上限。`source`不使已运行进程加载新配置。

## 修改速度参数并编译

在自动程序维护退出后，打开车辆参数文件。

```bash
cd /home/jetson/forklift_ws_v2
gedit config/vehicle.yaml
```

修改`motion`段后保存文件。

| 参数 | 对应速度或上限 | 当前值 |
|---|---|---|
| `cruise_speed_mps` | 空载/载货道路速度 | 0.40m/s |
| `withdrawal_speed_max_mps` | 放货后抽叉 | 0.15m/s |
| `retreat_speed_max_mps` | 载货/空叉直线退离 | 0.15m/s |
| `precision_speed_max_mps` | 精靠总上限 | 0.08m/s |
| `pickup_outside_speed_max_mps` | 取货视觉精靠上限 | 约0.07786m/s |
| `insertion_speed_max_mps` | 独立直线插叉主段峰值 | 0.10m/s（用户已实测认可） |
| `precision_speed_min_mps` | 插叉末端及其它低速段 | 0.03m/s |

插叉主段只修改`insertion_speed_max_mps`，或运行`./forklift speed --insertion 0.10 --apply`。
当前按剩余行程减速，约剩20cm开始降速、最后6cm为0.03m/s，实际入盘深度仍为88cm。

提高速度时，`max_steered_wheel_speed_mps`和`max_traction_demand`也需要匹配。
可将下方示例数值替换为选定的速度，让现有工具同步底层上限。

```bash
./forklift speed --navigation 0.4 --insertion 0.10 --withdrawal 0.15 --retreat 0.15 --apply
```

文件保存后执行编译、加载环境和检查。

```bash
cd /home/jetson/forklift_ws_v2
./forklift build
source /opt/ros/humble/setup.bash
source install/local_setup.bash
./forklift check
./forklift speed
```

`./forklift build`内部使用colcon，并清理继承的ROS工作区环境。
习惯手动编译时，可在新开的干净终端中执行下面这组指令。

```bash
cd /home/jetson/forklift_ws_v2
source /opt/ros/humble/setup.bash
colcon build --base-paths src --symlink-install --cmake-args -DBUILD_TESTING=ON
source install/local_setup.bash
./forklift check
./forklift speed
```

检查通过后，下一次启动程序读取新的速度参数。日常调速也可直接使用`./forklift speed`工具。
详细参数关系见[操作指南](OPERATIONS.md)。

## 启动完整循环与正常退出

场地复位、车在4号空载完全退叉、1号备盘、2/3清空、充电线拔除、急停值守和第二盘补货具备后，执行一条命令。

```bash
sudo /home/jetson/forklift_ws_v2/forklift cycle --confirm-field-ready
```

执行该参数即确认上述现场事实。入口自动核对配置和既有CAN锁、建立本轮独立现场记录、
备份原任务、预检、新建任务并从4号启动。任一步失败即停止后续启动步骤。
本轮记录位于`evidence/production_cycle/cycle_日期_时间_随机后缀/`。
此入口用于场地已复位的新一轮，当前任务原位恢复按下方详细入口操作。

每轮开始前核对车辆位置、空载完全退叉、1号备盘、2/3号清空、路线清场、急停值守和第二盘补货。
充电结束后确认已经拔线并按原车流程恢复可行驶状态，将这些事实写入当次测试包络。

在`evidence/production_cycle/envelope.yaml`填写当次测试编号、现场状态和回滚点。
依据当次实物、唯一写入者核对、急停值守和明确启动指令填写对应确认字段。
该文件在每轮结束后保持停用，启动前应更新为当次真实确认。

下面整组命令用于场地已复位、车辆实际位于4号的新一轮。

```bash
cd /home/jetson/forklift_ws_v2
./forklift status
./forklift check
gedit evidence/production_cycle/envelope.yaml
sudo ./forklift mission-initialize --confirm-empty-field --confirm-empty-vehicle --replace-existing
sudo ./forklift run --envelope /home/jetson/forklift_ws_v2/evidence/production_cycle/envelope.yaml --initial-pose-station 4
```

`mission-initialize`新建任务并重置放货占用，`run`核对包络并通过唯一Owner执行完整循环。
各行分开执行，`cd`行末无需反斜杠。续接未完成任务时先按物理边界核对快照，使用对应恢复入口。
带日期的`evidence/.../start.sh`对应各次独立验收记录；日志和现场确认随对应轮归档。
运行与原位恢复的详细命令见[操作指南](OPERATIONS.md)。

需要维护退出时，先确认车辆已停车，在运行终端按`Ctrl+C`，等待退出完成后检查状态。

```bash
cd /home/jetson/forklift_ws_v2
./forklift status
```

退出后应看到生产进程结束，两路CAN均为`LISTEN-ONLY`。完成态保留2/3号占用，
下一轮按届时实际场地复位事实初始化。未完成任务按物理边界核对后续接，保留已完成进度。

## 打开RViz查看地图和雷达

在桌面新终端执行。

```bash
cd /home/jetson/forklift_ws_v2
source /opt/ros/humble/setup.bash
source dependencies/install/local_setup.bash
source install/local_setup.bash
ROS_DOMAIN_ID=0 FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/config/control_udp_transport.xml" rviz2
```

打开后将`Global Options → Fixed Frame`设为`map`。实时地图和雷达在生产程序运行时显示。
RViz与生产图使用`ROS_DOMAIN_ID=0`及同一DDS配置；从离线分析终端打开时也保留上面的显式设置。
使用`Add`添加`Map`、`LaserScan`、`Path`或`TF`，话题可在`By topic`中选择。

| 显示内容 | 话题 |
|---|---|
| 地图 | `/map` |
| C32扫描 | `/scan` |
| 全局路径 | `/plan` |
| 三台近场雷达 | `/forklift/olei/front_left/scan`、`/forklift/olei/front_right/scan`、`/forklift/olei/fork/scan` |

## 故障时怎么判断

先记录当前阶段、任务版本、最后有效位姿/叉高、Owner/Safety/动作保持原因和源时间。
一次停车可能来自不同责任模块，不能统称“障碍”或“程序卡死”。

| 现象 | 优先核对 | 处理边界 |
|---|---|---|
| 道路停住、有近场点 | OLEI scan/health、Safety方向和载荷外廓、实物 | 真障碍移除并连续清空后自动续行 |
| Nav2无路 | 当前C32 scan、全局/局部地图、Keepout、TF源时间 | 有安全路才绕；错误定位时不能继续加搜索预算 |
| TF旧/地图障碍斜带 | LocalizationQuality、同时间TF、C32与冻结地图匹配 | 当前出口缺口未修，先维护停车和核验定位 |
| 精靠反复后退纠偏 | Pivot后轴偏/航向、D435i连续有效帧、托盘可见面 | 最终3cm/1°不放宽；先离线复现再小改 |
| 插/退叉缺帧 | 当前token、相机/轮速/局部odom源时间及累计行程 | 同进程一致证据恢复可续，矛盾或跨重启部分插叉需物理复核 |
| 叉高不达标/下降 | 实测高度、UP/DOWN原始CAN、供电和动作阶段 | 不凭“loaded”跳过高度核验，不盲重放升降 |
| UDP缺包 | 完整scan revision、源时效、协议/时钟错误 | 前向缺包现丢半圈等完整新圈；协议/乱序仍锁存 |

普通障碍保持不退出进程，Owner持续PARK；维护退出用于明确停机/修复。
尽量原位保留任务，只有真实起点无法安全规划或物理需复位时才安排人工移动，不统一要求回4。

## 完整回滚备份

保留当前已有的最新完整实车成功基线，目录为
`/home/jetson/forklift_ws_v2/evidence/release_baselines/repeat_20261117_6_55/`。

- `workspace.tar.gz`包含该版本的源码、安装程序、准入C32依赖、配置、工具、测试、核准地图及文档。
- `manifest.json`保存逐文件SHA-256及完整包校验结果，2073个文件已读回核验。
- `README.md`记录恢复方法和该版本对应的完整循环证据。

恢复时先解压到审查目录，按manifest核对后恢复所需软件，再编译检查。
恢复对象为软件版本，当前任务快照和现场托盘占用应按实际状态核对。

## 接手验收单

能在代码中找到每条命令/状态的唯一所有者；能用`check/build/test`离线验证；
能解释任务与实物如何对齐、停车原因和恢复边界；能区分旧成功、修复后续测及当前未完成轮。
完成实车后保存配置哈希、任务最终态、20秒PARK和退出双CAN只听记录，再更新实施状态。
