# 第三方依赖准入

基础构建underlay仅`/opt/ros/humble`；旧工程和未登记本地前缀禁止参与。
`./forklift build`清除继承的overlay变量后构建本项目10包。

## 系统ROS 2 Humble

- Cartographer ROS及消息：冻结地图定位与离线建图。
- Navigation2 1.1.20：planner、controller、BT、map/costmap、lifecycle、Smac Hybrid、RPP、velocity smoother。
- pointcloud_to_laserscan 2.0.1：C32扫描投影。
- realsense2_camera及消息：D435i官方采集。
- robot_localization为已准入系统工具，当前是否进入图以生产launch为准。

普通规划和跟随使用官方插件，不使用旧工程修改的Nav2树或旧进展检查器。
V2当前`HoldAwareProgressChecker`是小型接口适配：Safety保持期间暂停进展计时，
不生成路径、不发车辆命令；它属于现有工程，不应被旧“只能用原生进展检查器”描述误删。
行为恢复只加载原生Wait及清图，不加载Spin/BackUp/DriveOnHeading来绕过叉车动作约束。

## 固定C32依赖

仓库`https://github.com/Lslidar/Lslidar_ROS2_driver.git`，版本5.1.1，固定commit：
`ecd9a836a922db714236aba7a0f54508adcb7e0e`。
锁定清单`dependencies/lslidar.repos`，合并Release安装`dependencies/install/`。

`./forklift run`在基础ROS后加载该准入前缀，再加载本工作区，并最后核对/优先解析此驱动和消息。
手动诊断launch若仅source本项目install，可能报“C32 driver dependency is absent”；
必须显式加载准入依赖，不借用`/home/jetson/Lslidar_ROS2`、`install_tao`或旧工程来补齐。

## 诊断与可选工具

AMCL `1.1.20-1jammy.20260916.053520`仅曾用于静止定位比较，不进入生产。
3D建图、slam_toolbox、RTAB-Map不属于核心循环依赖。增加依赖不授权启动传感器/CAN。
版本可用包管理器只读查询；升级前记录真实版本，不凭历史安装说明推定当前系统状态。
