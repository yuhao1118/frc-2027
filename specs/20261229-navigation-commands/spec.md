# 导航命令与创建入口的依赖

**Lite · 2026-12-29 · 已在本地实施并验收，待审阅。** Yuhao 指定 `BasePathfinding`，确认“写 spec，然后开干”。基线 [#34](https://github.com/yuhao1118/frc-2027/pull/34) 已合入 `73cbbe3`。本次仅调整命令包内的职责和评审提示，保留[原验收记录](../20261229-pathplanning-navigator/spec.md)。

## 问题与决定

想查单点和多点寻路何时给底盘发速，原来得从命令跳回创建命令的 Navigator。两个工厂都传入 `this`，命令反过来读 `requirements`、调用 `runTo` 或 `runThrough`，退出时再回去调 `stop`。前面三个公开成员在仓库内只有这两条命令使用。容器关闭也会调用 `stop`。

原方案明确让 Navigator 组织执行。后续沿线改动相对 `0c2b674` 只给 Navigator 加了六行，两个寻路命令未变。#33 前后的设计指南都提醒过依赖环。上次评审确认了外部用法和运行结果，漏掉了把构造、执行与退出放在一起检查。测试通过也无法说明这三个成员应当公开。

这次沿用同包直接对位、沿线驾驶的依赖方向。外部仍从 Navigator 按目标创建命令，两个寻路命令组合一份 BasePathfinding，后者不实现 Command。两者共用同一段等路、交轨、跟随和清理流程，拆回两个命令会重复时限和发速判断。这个归属问题可由本仓库完整调用方判定，不涉及外部算法选型。

```text
src/main/java/frc/robot/
├── pathplanning/
│   ├── ~ Navigator.java                 装配、四个工厂、预热、周期采集和容器关闭
│   ├── commands/
│   │   ├── + BasePathfinding.java       共用协程、底盘资源及退出清理
│   │   ├── ~ PathfindToPose.java        单点配置、接管和本次结果
│   │   └── ~ PathfindThroughPoses.java  门序、净空、通知和本次结果
│   └── ~ AGENTS.md                      寻路时序的阅读入口
└── ~ robotstate/AGENTS.md                更新 PoseState 读取方
~ ARCHITECTURE.md                         定位到调度和输出的实际调用
~ docs/guidance/software-design.md         装配、运行依赖与合理回调的判断
~ .agents/skills/frc-design-review/SKILL.md  在设计和复核时引导检查
```

## 范围和通过条件

- **FR-1** 根入口只向下装配。两个寻路命令构造器首参改为 BasePathfinding。共用类及构造器支持跨包装配，停车供容器关闭共用。执行方法和资源集合仅包内可见。四个命令都不引用 Navigator。使用四个工厂的调用方无需改动。直接使用原构造器或上述三个公开成员的外部代码需迁移到工厂。
- **FR-2** 每趟独立保存配置和结果，重新取实测、启动反馈、创建检查器与跟随器。单点建轨失败继续等候选，单门也核预算，多圈交轨后再让一拍。取消当拍停车并清规划。调度前采集、时限、日志、回放、四个算法包和两种直接驾驶全部保持。
- **FR-3** 结构评审能发现原例，也能解释为什么机制命令操作自身资源、订阅者接收状态无需拆层。不增通用检查框架。

按[任务](tasks.md)和[验证](test-plan.md)执行。已获准提交、推送并创建草稿 PR，供 Yuhao 审阅。未授权合并或操作实车。

## 验证结果

**结构。** 分支 `codex/navigation-commands`，生产改动限于计划的四个文件，共 424 → 465 行。Navigator 从 232 行缩至 79 行。新增的 [BasePathfinding](../../src/main/java/frc/robot/pathplanning/commands/BasePathfinding.java) 196 行，代价是多一份类声明、导入和构造注入。单点命令 89 → 88 行，门序命令 103 → 102 行。除 `runTo`、`runThrough` 的访问级别外，从原 `stop` 到 `follow` 末尾逐行一致。命令退出和 [RobotContainer.close](../../src/main/java/frc/robot/RobotContainer.java) 仍走同一份清理。

`javap -public` 确认 Navigator 保留构造器、四个工厂和 `warmUp/readInputs/stop`。BasePathfinding 只公开构造器和 `stop`。`jdeps` 确认两个寻路命令都依赖 BasePathfinding，四个命令均无 Navigator 引用。改候选交付当拍的发速判断可直接看 `commands/BasePathfinding.follow`。沿线驾驶的输入和保持循环不变。

**复核方法。** 从[根入口](../../AGENTS.md#7-agent-工作流与-skill)进入[设计 Skill](../../.agents/skills/frc-design-review/SKILL.md)和[软件设计](../../docs/guidance/software-design.md#谁创建对象运行时又依赖谁)。一次独立静态复核只使用更新的通用指南和 Skill，业务代码、模块说明均取合入版。复核者自行指出两个工厂传入 `this`、三个只供命令使用的公开成员，也找到了关闭时仍要保留的 `stop()`。另走读 [Drive.lockWheels](../../src/main/java/frc/robot/subsystems/drive/Drive.java) 和 [ControlBindings](../../src/main/java/frc/robot/controls/ControlBindings.java)。前者退出时请求底盘停车，后者用 `pose::atGoal` 给灯效提供状态，两者都保留。

**构建。** macOS arm64、WPILib Java 25，`build :simChecks -PtestTier=withSpecial --continue` 和 Spotless 通过。机器人 317 项（含 NavigatorTest 15 项、RobotContainerTest 26 项）、物理库 52 项、驾驶站输入 8 项，共 377 项，无失败或跳过。

### 练习场 SIM

蓝方，种子 6766，默认反馈和模型，关闭画面流，保留视觉定位。场景按[验证计划](test-plan.md)运行。单点预期 (15.2, 4, 0°)，三桩预期第 16 门 (6, 4, 0°)。位置误差按停车后最大值计。

| 场景及运行编号前缀 | 实测 | 真值位置误差 | 估计位置误差 |
| --- | --- | ---: | ---: |
| 单点 Auto `9c8f78c9` | 34.999 ms 交轨并发速，4.685 s 到达 | 11.7 mm | 12.2 mm |
| Back 复测 `1c32dbe1` | 19.502 ms 交轨并发速，4.750 s 到达 | 11.1 mm | 11.5 mm |
| 连续过门 `9c93ffcc` | 283.629 ms 交轨，293.367 ms 发速，16 门、6.0018 圈 | 9.5 mm | 9.7 mm |
| 重启复测 `6134c856` | 第 8 门中断，重启后 16 门、6.0008 圈 | 9.8 mm | 12.5 mm |

`pathfind-cancel-5f2555e0` 七次寻路覆盖松开、推杆接管、重按、锁轮、断连、禁用和模式切换。逐拍断言通过，接管发生在 1196070.106109 s。

**首次失败保留。** Back `515e1afb` 跟随时，1195974.717318 s 首次记录物理丢时 11 ms，随后累计 22 ms。[物理时钟](../../simulation/core/src/main/java/org/frcsim/physics/StepClock.java) 记录超过每批子步预算的时间。[场景有效性检查](../../src/simtest/java/frc/robot/drive/ArenaChecks.java) 要求活动期间丢时不增加，故导航虽返回 SUCCESS，整车验收仍判失败。原配置复测通过。

重启 `bf5d853e` 第二趟过第 8 门后，相邻里程计采样 1196125.313916 s 与 1196125.414110 s 相隔 100.194 ms。[位姿估计器](../../src/main/java/frc/robot/subsystems/drive/DrivePoseEstimator.java) 在间隔达到 100 ms 时中断历史并撤销精定位。1196125.421708 s 的 `Precise` 变为 false，导航记 FAULT，底盘当拍回到 Idle，未完成 16 门。该次物理丢时为零。两次异常的上游时序原因均未确定，未修改控制或验收门槛。

**重启复测。** 原配置 `restart-6134c856` 通过。下图是本次 AdvantageScope 记录，窗口为 1196214.0–1196239.6 s。蓝线是已过门数。游标所在的第 8 门取消拍（1196221.036248 s）底盘请求回到 Idle。下一拍计数归零。手动归位后，第二趟从第 1 门开始，在 1196238.506473 s 完成第 16 门并返回 SUCCESS。六圈与终点误差来自完整日志断言。

![第 8 门取消时底盘停车，重启后重新过完 16 门](assets/restart.png)

### 回放与范围

七份本次日志均用当前程序完成回放，含两份首次失败。逐份核对 `practice-v3`、14 个标签和原格图。每份有 121 对可比较输出，17 对寻路字段及底盘控制一致。控制台文本有差异，六份调度事件的 JSON 文本有差异。解析后共 242 个事件的字段、时刻和顺序一致。每份另有 219 项未配对（208 项 Simulation、8 项 AlertGroups、2 项 Logger、1 项本地 MapFile），不计入一致项。回放验证相同输入下控制重算，不能排除桌面仿真的间歇性时序问题。

本地未运行年度地图矩阵、实车或部署。远端 CI 见 PR 检查。未改变控制阈值、地图、回放格式或手柄和自动入口。
