# 后续会话交接

更新于2026-11-17。人工操作见[HUMAN_HANDOFF.md](HUMAN_HANDOFF.md)，验收事实见[IMPLEMENTATION_STATUS.md](IMPLEMENTATION_STATUS.md)。

## 最新版本确认

用户于2026-11-17明确表示“新的我测试过，效果可以”，要求将本版新建上传GitHub。
本版插叉主段独立0.10m/s、末端0.03m/s，修正远处提前停车回中及视觉交接前异时刻行程比较，
增加`sudo /home/jetson/forklift_ws_v2/forklift cycle --confirm-field-ready`一键入口。
10包构建、1071项包测试、46项工作区检查通过。新实车轮的精确耗时和重试次数未额外统计。
下述两轮连续成功数据为提速前基线。

## 当前现场与用户确认

用户已认可充电后首轮带障碍完整循环，随后两次分别明确确认场地复位并要求再次循环。
最近两轮连续完整成功，最后用户确认“无障碍也完成了”。车辆已自动返4、正常退出，双CAN只听。
最新任务6/55/step5/action0，empty/complete/reversible。2/3号各有本轮放下的一盘，下一轮需要届时实物复位事实。

## 已有证据

- `evidence/production_cycle/cycle_20261117_postcharge/`完整6/57，约14分44秒，3次精靠重试，用户确认带障碍验收效果符合要求。
- `cycle_20261117_postcharge_obstacle/`部分插叉证据过期，恢复后的航向超出插叉轴，PARK且未升叉，未完成整轮。用户确认托盘落地、入孔正常，随后明确整个场地恢复并回4。
- `cycle_20261117_restart4/`同一生产版本完整6/53，865.72秒，1次精靠重试，20秒PARK通过。
- `cycle_20261117_repeat_after_restart/`紧接前轮完整6/55，954.18秒，2次精靠重试，20秒PARK通过。5段前向Safety保持自行恢复，最长8.07秒，保持期间双CAN心跳连续，用户确认无障碍完成。
- 最新Owner PID13955全程同一进程，正常退出，312帧停车牵引反馈零、升降零，H2/H0心跳最大间隔约77.9/126.0ms。

每轮各有包络、配置、CAN、ROS录包、完成态、停车核验及result.json。文件夹名不代替现场障碍确认。

## 代码与保留边界

必读AGENTS.md、README、PROJECT_REQUIREMENTS、ROADMAP、ARCHITECTURE、MIGRATION_MANIFEST。
旧工程只读，不可source。仅一个双CAN Owner和一个简单C++任务执行器。不要派并行代理。

生产源码与三份配置已包含上述用户实测认可的插叉/精靠修正。未采用舵角跟随速度缩放和视觉滤波候选。
本轮全面审核唯一新增生产修复为OLEI前向丢包丢弃不完整圈、下一完整圈恢复，协议/时钟矛盾仍锁存。
10包构建、1066项包测试、39项工作区检查、117个生产cpp静态分析已完成。

定位间歇中断根因与导航出口LocalizationQuality持续核验缺口仍保留。用户曾要求低频问题暂缓，候选已撤回。
精靠重试和左右晃动保留优化空间，所有特殊停车自动恢复与高速能力按已记录边界处理。
已有完整成功、失败保护保持和人工整场复位后重启记录，不能将部分插叉跨重启盲目重放。

## 视觉诊断资料

11月16日321帧原始云已通过正式C++入口复现角度跳变。旧三帧过滤、慢舵轮模型和分位数候选均无整体改善。
材料在`evidence/offline_2026-11-17/precision_review/`与`precision_closed_loop/`，缺独立真值时不宣称实车精度。
首个补充深度录包因继承ROS_DOMAIN_ID=30为空。第二个在域0成功取得559帧深度图及标定，共2626条消息，
位置为`cycle_20261117_postcharge_obstacle/precision_depth_bag`，包含精靠末段到插叉初段，缺同步彩色图。
生产及现场RViz使用ROS_DOMAIN_ID=0及control_udp_transport.xml，离线回放隔离域。

## 操作与回滚

交接手册已包括修改速度、编译、source、检查、标准新任务启动、维护退出和RViz完整命令。
文中cd与sudo命令分行执行，cd行末无需反斜杠。带日期的证据start.sh保留各自任务、日期和防覆盖条件。
最新完整回滚位于`evidence/release_baselines/repeat_20261117_6_55/`，软件恢复保留当前任务及控制代高水位。
默认现场包络在完成后停用，下一轮依据届时实物和值守确认更新。
