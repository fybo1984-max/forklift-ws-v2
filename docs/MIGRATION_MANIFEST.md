# 迁移依据与禁止项

旧工程`/home/jetson/auto_car_tjy`只读。V2为`/home/jetson/forklift_ws_v2`。
初始迁移基线提取于2026-10-23；后续行为对照使用旧工程不可变标签`accepted/full-cycle-20261102`。
本文件说明依据，当前运行值以三份YAML为准。

## 已迁移事实

- 核准Cartographer状态、Nav2占据地图及SHA-256清单。
- 车体坐标、有效轴距、空/载外廓、转向与叉高反馈标定。
- C32/OLEI网络和安装外参，H30/D435i驱动与测量边界。
- 双PCAN拓扑：H2 60ms、H0 100ms、帧间3ms；禁止恢复旧20/30ms时期设置。
- 1/2/3/4站点、两盘循环、20cm绝对运输叉高与约88cm实际入盘深度。
- 接触前纠偏、遮挡插退叉、4号外侧点/Pivot/倒入/调正/PARK行为。

V2重新实现车辆协议/Owner、Safety、任务持久化和叉车动作原语，不复制旧工程业务大包。
定位、规划、跟随使用准入的官方组件。

## 补齐的遗漏与后续调整

- 旧成功链的scan去地面已补回现有C32适配器：受约束三点RANSAC和最小二乘细化。
  只改变扫描分支，3D点云保留记录。真实录云/原生规划及实车证据保存在`evidence/`。
- 0.88m按越过托盘面的深度计算，另加精靠安全间距，修正早期V2总行程误用。
- 3号用户认可的14cm/1°/3cm最终几何已进入YAML；不能按迁移初始坐标回退。
- 道路0.4、抽叉/退离0.15m/s及0.8m膨胀来自用户后续要求。

## 后续核对发现

旧成功标签中的三帧`PalletObservationFilter`未进入V2单帧几何链。录包已证实相机角度抖动会触发重试，
旧过滤候选的输出间隔仍需配合当前链验证。证据在`evidence/offline_2026-11-17/precision_review/`。

## 不进入生产

Wheeltec串口底盘、`senior_akm`、ZLG/CAN Bridge、单`can0`、Host2、语音/GPS/RRT/多机演示，
旧站点脚本、旧全套Nav2改版、重复Python控制链及旧运行underlay。
历史现场脚本仅是证据，不能复用其PID、任务代或物理确认启动新一轮。

Cartographer离线2D建图可用；LIO-SAM 3D、slam_toolbox比较、RTAB-Map均不是核心循环依赖。
AMCL曾安装为静止比较工具，未进入生产图，固定试验odom不能支撑移动车辆。
依赖具体版本见[依赖清单](DEPENDENCY_MANIFEST.md)。
