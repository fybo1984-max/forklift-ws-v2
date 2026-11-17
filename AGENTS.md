# AGENTS.md — Clean Forklift Workspace Rules

1. Read `README.md`, `docs/PROJECT_REQUIREMENTS.md`, `docs/ROADMAP.md`,
   `docs/ARCHITECTURE.md`, and `docs/MIGRATION_MANIFEST.md` before changing code.
2. The old workspace `/home/jetson/auto_car_tjy` is read-only evidence. Never source it as a runtime underlay for this workspace.
3. `/opt/ros/humble` is the only permitted build underlay until a dependency is explicitly admitted.
4. No package may open CAN or publish a vehicle command until its module gate is marked accepted in `docs/IMPLEMENTATION_STATUS.md`.
5. Exactly one process may own both CAN interfaces. Safety, mission, docking, and navigation publish intent only.
6. Operational holds never terminate the control process. Obstacle holds preserve task state and require continuous parking heartbeat output.
7. C32 is the localization and global-planning lidar. The three OLEI lidars are near-field safety inputs only.
8. Runtime values come from `config/vehicle.yaml`, `config/sensors.yaml`, and `config/mission.yaml`; do not add hidden field constants.
9. Implement one bounded module at a time: contract, unit tests, offline verification, then integration. Do not add speculative recovery branches.
10. Use mature ROS 2 components where possible. Keep project code focused on forklift-specific adapters and policy.
11. Comments must explain safety intent, units, frame conventions, and non-obvious tradeoffs. Do not narrate obvious syntax.
12. Real-vehicle tests require a written test envelope, a single CAN writer check, an attended operator, and an explicit rollback point.
13. 最小生产链优先于功能堆叠：`Nav2到站外对齐点 -> 现有Pivot -> D435i精靠/取放`。后续阶段
    不得反向成为前一阶段的准入条件；尤其D435i不得阻断普通导航或Pivot。
14. 修复问题必须先修改直接责任模块。不得为了绕过一个明确故障新增监督器、协调器、门禁、
    状态机或站点专用分支；新增运行层必须证明现有成熟组件无法承担，并得到用户明确确认。
15. 每个生产动作只保留一个实现和一个状态所有者。普通路径由Nav2负责，近场停车由Safety
    负责，车辆输出由唯一双PCAN Owner负责，顺序由一个简单C++任务执行器负责。
