# 两轮连续完整成功的回滚版本

固定版本标记为`20261117-two-cycles-pass`，固定时间为2026-11-17T17:11:40.727048+08:00。用户已明确确认当前两次循环全部完成，要求保留供后续回退。

| 连续实车记录 | 完成态 | 用时 | 精靠重试 | 停车核验 |
|---|---|---|---|---|
| `cycle_20261117_restart4` | 6/53 complete/empty | 约14分26秒 | 1次 | 20秒PARK通过 |
| `cycle_20261117_repeat_after_restart` | 6/55 complete/empty | 约15分54秒 | 2次 | 20秒PARK通过 |

两轮均完成`4→1取→2放→1取→3放→4`，每轮使用同一Owner进程，过程中无维护重启或人工挪车。详细证据目录记录于manifest的verified_consecutive_rounds。最新无障碍完成及此前带障碍验收均有用户现场确认。原始失败记录仍保留在对应测试目录。

## 完整软件包

`workspace.tar.gz`包含源码、已安装程序、准入C32依赖、三份运行配置、活动地图、工具、测试、文档及停用的默认现场包络模板。共2073个文件，已重新检查当前工作区清单与哈希，并逐项读取归档内容校验一致。可用符号链接已物化。

包内包含当前未提交的工作区改动，恢复依据为完整软件包和逐文件manifest。当前Git HEAD `36ede27689c214bd123318699fb857d527c1a955`作为来源信息记录。

归档SHA-256为

```text
6e1c28f7ec53ee0bdc26b5015347e8c93402e7c838f47b9e9b902b0cb421e7a2
```

## 后续恢复

先确认生产Owner退出及双CAN只听，再在独立审查目录解压、核对manifest中的文件哈希，按交接手册恢复软件与运行检查。可先用下面的命令校验归档。

```bash
cd /home/jetson/forklift_ws_v2
sha256sum evidence/release_baselines/repeat_20261117_6_55/workspace.tar.gz
```

实际恢复使用原工作区路径`/home/jetson/forklift_ws_v2`。系统ROS、PCAN驱动和主机库沿用已准入环境，详见归档内DEPENDENCY_MANIFEST。源码、安装程序和配置应作为同一个版本恢复。

当前任务、现场托盘占用和车辆控制代高水位独立保留。归档排除了runtime/及/var/lib/tjy_forklift，恢复后依据届时实物核对任务。现场包络模板为停用状态，下一次实车使用届时现场确认。

本目录仅保留这一份完整软件包、manifest和恢复说明。
