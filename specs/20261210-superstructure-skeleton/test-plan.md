# 测试计划

范围：macOS 上的普通测试、桌面仿真和回放。不涉及实车。

## 1. 结构与文档

| 需求 | 检查项 | 命令或操作 | 预期结果 |
| --- | --- | --- | --- |
| FR-001 | 目录符合组件表 | `ls src/main/java/frc/robot/superstructure` | 必选 5 个业务 Java 文件加可选的 `MechanismKinematics.java`，以及 `AGENTS.md`；`field/` 下有 `ReefGeometry.java` |
| FR-001 | 类名符合命名表 | 对照 plan 第 2 节 | 每个类名都能在后缀表里找到 |
| FR-002 | 机构提供标准能力 | 阅读 `Elevator`、`Arm`、`Intake` | 三个机构都有到位和运动计时的查询；手臂和 intake 有三项物料查询 |
| FR-002 | 宿主类不含这些判断 | `grep -n -E "SystemState\.(CORAL\|ALGAE)_" src/main/java/frc/robot/superstructure/Superstructure.java`；阅读到位、超时、物料相关的代码 | 前者无输出；后者只调用机构的查询 |
| FR-003 | 状态的定义集中 | 阅读 `CoralGraph`、`AlgaeGraph` | 每个文件先是状态表，再是逐状态的小块；机构目标只在 `SuperstructureState` |
| FR-005 | 模板和文档入口 | 查看 `docs/reference/templates/`；从根 `AGENTS.md` 的任务导航进入模块规则和流程说明 | 有三份模板；机构模板和实际的 `ArmIOSim`、`IntakeIOSim`、`ElevatorIOSim` 的写法一致；文档与代码一致 |

## 2. 普通测试

| 需求 | 命令或操作 | 预期结果 |
| --- | --- | --- |
| FR-002 | 运行机构的单元测试 | 每个机构都有到位、运动计时的用例；手臂和 intake 各有物料判断的用例 |
| FR-004 | `./gradlew spotlessCheck build` | 通过，没有失败的测试 |
| FR-004 | 比较 `SuperstructureTest` 的断言 | 原有 51 个用例的断言不变，只改了类名和类型的引用 |
| FR-004 | 运行合并后的 `MechanismKinematicsTest` 和 `ReefGeometryTest` | 原有用例全部保留并通过 |

## 3. 仿真

用重构前的六个场景重新运行，证据放 `.trae/verification/superstructure-skeleton/`。

| 需求 | 场景 | 预期结果 |
| --- | --- | --- |
| FR-004 | 远场 L4 得分、近 reef L3 得分、准备中取消、动作中禁用再使能、地面取料并转运、Algae 取料并得分 | 六个场景通过；状态序列和持料变化与 `.trae/verification/commands-v3/` 里的同名日志一致 |
| FR-004 | AdvantageScope 截图 | 取料转运日志的三张道具截图和状态时间线，画面与重构前一致 |

## 4. 回放

重构前用当前代码回放过六份源日志，结果保存在 `.trae/verification/commands-v3/`。重构后用同一批源日志再回放一次。

| 需求 | 命令或操作 | 预期结果 |
| --- | --- | --- |
| FR-004 | `AKIT_LOG_PATH=<源日志> ./gradlew run` | 生成回放日志 |
| FR-004 | `scripts/wpilog_query.py replay-compare <回放日志>` | 每份日志比较 145 对输出，143 对一致；有差异的仍然只有 `Console` 和 `Scheduler/Events` |
| FR-004 | `Scheduler/Events` 按 JSON 解析后比较 | 事件和时间戳与源日志相同 |
| FR-004 | 比较 `MaterialFeedSinceSec` 和 `ClearSinceSec` 两个日志字段 | 与重构前的回放结果相同 |

## 5. 未验证项

- 实车、Windows 和 Linux。
- 新赛题下的实际接入，只能用当前的 2025 赛题验证模板和模块规则。
