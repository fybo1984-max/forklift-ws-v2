# TJY Forklift V2

最后整理于2026-11-17。充电后固定版本已完成一轮实车循环，车辆自动返4，程序已维护退出，双CAN只听。

目标循环：`4 → 1取货 → 2放货 → 1再次取货 → 3放货 → 4持续停车`。
同一固定版本已通过带障碍和无障碍完整循环，用户已确认两种场景的现场结果。
最近两轮连续完整通过，用时约14分26秒、15分54秒，精靠分别重试1次、2次，均自动返4并通过20秒PARK核验。
当前车辆在4号维护退出、双CAN只听。具体事实见[实施状态](docs/IMPLEMENTATION_STATUS.md)。

当前发布标记`v2026.11.17-insertion-010`，插叉主段0.10m/s及精靠修正已获用户实车测试认可。
发布信息见[本版记录](docs/RELEASE_20261117.md)。

## 阅读入口

- **接手工程、运行和故障处理**：[人工交接手册](docs/HUMAN_HANDOFF.md)。
- **目录、主要代码、算法原理**：[代码导读](docs/CODE_GUIDE.md)。
- **调速、构建与操作指令**：[操作指南](docs/OPERATIONS.md)。
- **本次发现、修复和未解决问题**：[审核报告](docs/CODE_AUDIT.md)。
- [需求](docs/PROJECT_REQUIREMENTS.md) · [架构](docs/ARCHITECTURE.md) ·
  [剩余验收计划](docs/ROADMAP.md) · [依赖](docs/DEPENDENCY_MANIFEST.md) ·
  [迁移依据](docs/MIGRATION_MANIFEST.md) · [后续会话交接](docs/NEW_CHAT_HANDOFF.md)。

## 工程边界

Cartographer负责冻结地图定位，Nav2 Smac Hybrid/RPP负责道路规划跟随，C32负责定位及道路障碍。
三台OLEI负责近场停车，D435i负责托盘精靠。一个简单C++任务执行器控制顺序，唯一Owner独占双PCAN。
参数仅来自`config/vehicle.yaml`、`config/sensors.yaml`、`config/mission.yaml`。
旧工程`/home/jetson/auto_car_tjy`只读，不作为运行或构建underlay。

## 离线常用命令

```bash
cd /home/jetson/forklift_ws_v2
./forklift status
./forklift check
./forklift speed
./forklift build
```

当前软件上限为道路0.40、抽叉0.15、直线退离0.15、精靠0.08 m/s。
当前插叉独立设为主段0.10、末端0.03 m/s，用户已实车测试并认可效果。
1.0 m/s道路、0.3 m/s精靠仅为未来能力目标，尚未实车验收。
实车启动前应按[操作指南](docs/OPERATIONS.md)核实当天实物、测试包络和值守条件。
充电期间不执行`run`、键盘控制或可写CAN切换。
