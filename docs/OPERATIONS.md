# 操作与调速指南

本文件是操作说明，命令不会在阅读时自动执行。充电后固定版本已完成整轮并退出，双CAN只听。

## 1. 查看与构建

```bash
cd /home/jetson/forklift_ws_v2
./forklift status
./forklift check
./forklift speed
./forklift build
```

`build`内部就是colcon build，并清除继承的ROS overlay，仅使用`/opt/ros/humble`作为构建underlay。
它构建`src/`下10包，启用测试和symlink install。不要在生产控制进程运行期间改配置或重新编译。

需要手动执行colcon时，在没有source旧工程或其它工作区的干净终端执行：

```bash
cd /home/jetson/forklift_ws_v2
source /opt/ros/humble/setup.bash
colcon build --base-paths src --symlink-install --cmake-args -DBUILD_TESTING=ON
source install/local_setup.bash
./forklift check
```

`source`只改变当前终端环境，不重启已运行进程。普通`source install/setup.bash`会递归加载构建时
记录的underlay；统一入口会清环境，避免历史overlay污染，建议日常用统一入口。
手动运行ROS诊断工具时加载当前准入运行依赖：

```bash
source /opt/ros/humble/setup.bash
source /home/jetson/forklift_ws_v2/dependencies/install/local_setup.bash
source /home/jetson/forklift_ws_v2/install/local_setup.bash
```

## 2. 修改速度

主文件`config/vehicle.yaml`的`motion`段。可以编辑YAML再编译；建议使用工具联动轮速和CAN上限。
下面示例使用当前配置，插叉主段0.10m/s已获用户实车测试认可。

```bash
cd /home/jetson/forklift_ws_v2
./forklift speed
./forklift speed --navigation 0.4 --insertion 0.10 --withdrawal 0.15 --retreat 0.15
./forklift speed --navigation 0.4 --insertion 0.10 --withdrawal 0.15 --retreat 0.15 --apply
./forklift build
./forklift check
```

第一条显示现值，第二条预览，第三条原子写入，随后构建并检查；下次程序启动使用新值。
只给一个参数会保留其它阶段设定。修改后的现场测试包络也必须覆盖新速度，不能仅改YAML就启动。

| 命令参数 / YAML键 | 功能 | 当前值 |
|---|---|---|
| `--navigation` / `cruise_speed_mps` | 空载及载货道路上限 | 0.40m/s |
| `--withdrawal` / `withdrawal_speed_max_mps` | 放货后抽叉 | 0.15m/s |
| `--retreat` / `retreat_speed_max_mps` | 载货/空叉直线退离 | 0.15m/s |
| `--precision` / `precision_speed_max_mps` | 精靠总上限、受约束入位/4号倒入，也用于键盘控制 | 0.08m/s |
| `pickup_outside_speed_max_mps` | 视觉精靠/托盘外进场；`--precision`联动 | 约0.07786m/s |
| `--insertion` / `insertion_speed_max_mps` | 独立插叉主段峰值 | 0.10m/s（用户已实测认可） |
| `precision_speed_min_mps` | 插叉末端及多个动作低速段 | 0.03m/s |
| `transfer_acceleration_mps2` | 插叉/抽叉/直线退离起步加速度 | 0.10m/s² |
| `docking_pivot_yaw_rate_rad_s` | Pivot独立角速度 | 0.20rad/s |
| `max_steered_wheel_speed_mps` | 舵驱轮硬上限，工具联动 | 约0.400073m/s |
| `max_traction_demand` | CAN牵引上限，工具联动 | 3083 |

插叉独立调速可执行`./forklift speed --insertion 0.10 --apply`，再构建和检查。
当前插叉约剩20cm起连续减速，最后6cm为0.03m/s，行程证据过期时保持停车。
旧YAML缺少插叉峰值键时按原最低速度运行。

手改道路/精靠速度时必须同时核对最后两项，不能上层加速而底层静默饱和。
工具按标定向上取整牵引量并对齐反馈包络，使用生产C++解析器验证，失败不替换文件。
导航平滑加/减速度在`mission.yaml → navigation.nav2`，当前0.10/−0.20m/s²。
这些不是已测紧急制动能力。未来1.0/0.3m/s尚未实车验收，不能作为日常值直接应用。

## 3. 实车新任务与恢复

场地已复位、车在4号空载完全退叉、1号备盘、2/3清空、充电线已拔、急停值守和第二盘补货具备后，可一键新建并启动。

```bash
sudo /home/jetson/forklift_ws_v2/forklift cycle --confirm-field-ready
```

该参数记录操作员对上述现场事实的确认。入口复用原预检、任务初始化和生产启动，
自动生成本轮独立包络并保存原任务备份，退出后停用本轮包络。

启动前先确认实际位置、退叉/载荷、1/2/3号占用、补货、值守、
路线及书面测试包络、回滚点，再核对`./forklift status`和唯一CAN写入者。

仅在**现场确已复位且明确要开始新任务**时，维护退出后使用：

```bash
sudo ./forklift mission-initialize --confirm-empty-field --confirm-empty-vehicle --replace-existing
```

已有未完成任务不执行初始化。恢复入口默认预览，用当次预览的epoch/revision核对当前记录，
只在明确物理事实和对应恢复边界下应用；不要抄历史参数或手改快照。

```bash
./forklift mission-recover-after-manual-withdraw
```

该入口仅处理已人工完全退叉、空载、托盘在取货位的恢复，不代表任意放货/载货异常可自动续行。
完整启动使用当次已核验包络，初始位姿必须对应实际停车位置。

```bash
sudo ./forklift run --envelope /绝对路径/当次现场包络.yaml --initial-pose-station 4
```

原位启动用`--initial-pose X Y YAW`（map、米、弧度），不能把历史定位种子当实际位置。
统一默认包络目前停用，最近成功轮使用独立的`cycle_20261117_repeat_after_restart/envelope.yaml`。
历史envelope中的当日确认不能自动沿用，启动前更新现场记录。程序结束后核对Owner退出及双CAN只听。
完成态重启会PARK，不自动清空2/3占用；新一轮仍需场地复位。

## 4. 人工挪车与RViz

只有在停止自动任务、有当次手动测试包络和现场值守时使用：

```bash
sudo ./forklift keyboard-teleop --envelope /绝对路径/当次手动包络.yaml
```

键盘入口与生产互斥，同样只有一个双PCAN Owner。充电时不使用。
RViz仅可视化，不承担雷达过滤、定位或避障；不打开RViz不会消除错误回波或错误定位。
在桌面新终端执行下面的完整命令。

```bash
cd /home/jetson/forklift_ws_v2
source /opt/ros/humble/setup.bash
source dependencies/install/local_setup.bash
source install/local_setup.bash
ROS_DOMAIN_ID=0 FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/config/control_udp_transport.xml" rviz2
```

将`Global Options → Fixed Frame`设为`map`，通过`Add → By topic`选择`/map`、`/scan`和`/plan`。
实时数据在生产程序运行时显示。离线录包分析使用隔离ROS_DOMAIN_ID及关闭的录包，
不要启动真实驱动或复用生产launch来做离线测试。

## 5. 离线回归

```bash
cd /home/jetson/forklift_ws_v2
source /opt/ros/humble/setup.bash
source install/local_setup.bash
colcon test --base-paths src --event-handlers console_direct+
colcon test-result --verbose
python3 -m pytest -q tests
./forklift check
```

包测试包含进程内/隔离ROS测试，不等于实车验收。详细本次日志在`evidence/offline_2026-11-17/full_audit/`。
