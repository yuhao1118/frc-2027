# 整车仿真分工与独立终点验收

2026-12-18 · [Full r1](spec.md) · `codex/agent-governance` · 基线 `3e0a15f` · [PR #4](https://github.com/yuhao1118/frc-2027/pull/4)。用户已批准当前方案和原分支交付。按计划先补规则，再拆分场景，最后修复终点判据。无范围变更。未合入 main。

## S1 如何确认能找到

这是目录和任务入口的静态走读，未另开 Agent 会话。此前只沿执行顺序读过一次，很容易漏掉“谁能猜到电梯要去 Teleop 文件找”的问题。

- “只讨论脚本能否移植，顺便给新测试目录取名”从[根规则](../../AGENTS.md#1-动手前先确定归属)和 [frc-debug](../../.agents/skills/frc-debug/SKILL.md) 都能进入[目录走读](../../docs/guidance/software-design.md#先从目录找一次)与[命名规则](../../docs/guidance/code-style.md)。切换工作区先重读本分支主文。对照 main、test 和同级包，确定小写 simtest，保留现有 Gradle 任务名。Full 和 Lite 模板都要求结构变化时核对预计路径与实际决定处。
- “只修文档错字”从根规则到文档维护规则，只检查受影响的入口，不要求设计表或额外审批。普通算法测试仍由 test 运行。
- 检查改动 Markdown 的本地链接与标题、两套模板复制到任务目录后的 12 个链接、4 个项目 Skill 的 YAML 头部和 `git diff --check`。现行入口无旧路径。历史 spec 保留原文，迁移前文件请从[当时的报告](https://github.com/yuhao1118/frc-2027/blob/3e0a15f0eb071f7397c5b75f29e7bfa98323758e/specs/20261217-acceptance/report.md)打开。

## S2 按队员的问题复核实际目录

| 问题与预计位置 | 最后打开哪里 | 相邻位置 |
| --- | --- | --- |
| 电梯要升多高，故障时怎样停 → elevator | [ElevatorChecks](../../src/simtest/java/frc/robot/elevator/ElevatorChecks.java) 定义上下位和停稳判据，[ElevatorScenario](../../src/simtest/java/frc/robot/elevator/ElevatorScenario.java) 管按键、等待和故障退出 | 改高度不动驾驶、驾驶站或周期推进 |
| 选弧线应该到哪里 → auto | [AutoChecks.expectedBlueEndpoint](../../src/simtest/java/frc/robot/auto/AutoChecks.java) 决定终点，[AutoScenarios](../../src/simtest/java/frc/robot/auto/AutoScenarios.java) 只操作驾驶站和等待 | 改验收预期不动控制或轨迹装载 |
| 增加另一种整车任务 → 对应业务包 | 同包放动作、判据和反例。在 [SimScenario](../../src/simtest/java/frc/robot/SimScenario.java) 登记一次，按使能次序列出检查 | 不改 Gradle、共用循环或输入协议 |
| 另一队模拟手柄 → scripts/sim | [公共接口和对应年度实现](../../scripts/sim/README.md) 单独编译，2027 工具自测保留在该目录 | 无需本队类、场景、日志或依赖版本 |

[Gradle 接线](../../gradle/simtest.gradle)复用原有桌面 JNI，普通构建不会启动整车。SimSession 负责发包和清理，SimLog 负责读表与分段。禁用停车单独由 [DriveChecks](../../src/simtest/java/frc/robot/drive/DriveChecks.java) 检查，不隐藏在驾驶站模式校验中。README、根入口、开发与验收指南、frc-run、日志和场景说明已同步。

## S3 误判复现和修复

迁完目录保留旧判据时，先跑 [AutoChecksTest](../../src/simtest/java/frc/robot/auto/AutoChecksTest.java)。构造已选 arc、初始化、实际运动、停稳、SUCCESS、FINISH 和 Idle 的使能区间，报告目标和估计位置都指向直线终点。旧代码放行，JUnit 明确报告期望抛错却没有抛错。另两个负例原来会失败，但无法区分目标错误和实际未停稳。

修复后同例在“arc 目标终点不符”处被拒。另验了只错朝向、目标正确但实际停错、停稳时间不足、等价角、超时原因优先和正确完成。实际停车偏 1 cm 可在原容差内通过，路线报告目标偏 1 cm 会被拒绝。报告目标仅留 1e-6 m 和 1e-6 rad 的数值余量。估计位姿、速度和持续时间沿用原控制阈值。只能由此确认运动、终点和退出，无法区分沿途形状不同但终点相同的两条路线。

## S4 本机验证

macOS arm64，OpenJDK 25.0.4.1，WPILib 2027 alpha 8。Gradle 使用 `--offline`。

- 改代码前的构建有 1/179 失败。`DriveIOSimTest.nativeAdvanceAndModuleTargetsProduceTracking` 报 0 号轮速度 -1.003 m/s，模型前向速度 +1.003 m/s。单独复跑该类 3 项通过。未改底盘或测试阈值，未确定偶发原因。
- `./gradlew spotlessCheck build simChecks simScenarios` 通过。普通测试 179/179，最终输入和判据测试 18/18，列出六个场景。`build --dry-run` 无整车任务。`jar tf` 核实机器人类和既有源码备份保留，无输入工具或整车验收类与源码。
- 单独核对 `simdriverCompileClasspath` 和字节码引用。2027 输入只依赖 JDK、WPILib，自测另用 JUnit。用 2026.2.1 桌面库和 JNI，`javac --release 17` 独立编译 common 与 wpilib2026，`java -ea sim.DriveExample` 通过。
- 缺场景名、未知名、非法路径、混用 GUI、混用 DS、空回放变量、残留 HAL 扩展、外部运行配置和无效种子共 9 种请求均非零退出，无 Robot 启动。

用 `./gradlew simAcceptance -Pscenario=名称` 逐个运行。蓝方 1 号站、起点 (2, 2, 0)、种子 6766。修复后两轮均为 6/6。下表列最终一轮，时间为源日志秒，位姿误差取成功帧。证据在本机 `.trae/acceptance/<场景>-<编号>/`。每次均有 run.txt、session.txt、source.wpilog、JUnit 和 HTML 报告。进程退出，5810 端口已释放。

| 场景 | 使能区间 | 结果 | 编号 |
| --- | --- | --- | --- |
| straight | 217456.128–217458.886 | 估计误差 8.2 mm / 0.001°，模型误差 7.9 mm / 0.006° | `d44e5201-35b8-4e86-9638-9df4f0cc3097` |
| arc | 217462.972–217466.671 | 估计误差 10.0 mm / 0.540°，模型误差 26.3 mm / 0.486° | `fa6e3f1c-b743-438d-808d-d4b749872277` |
| disable | 217470.830–217471.478 | 取消后 0.968 → 0.000 m/s，无重启 | `32f1d622-7915-48a1-b469-ef37de7e62d5` |
| restart | 217475.561–217476.206，217476.678–217481.217 | 先取消停车，再验 arc。成功时估计误差 4.9 mm / 0.298°，模型误差 12.8 mm / 0.336° | `92715bca-e721-453f-95b2-7dfbe4362fac` |
| teleop | 217485.281–217487.460 | 217486.300 接管，217486.919 重按，217487.070 断连 | `cea86cba-f587-4da6-a879-494a3b57836b` |
| elevator | 217491.578–217494.997 | 复位后上行至 1.1009 m，下行至 0.2009 m | `c456aa68-fccc-4cdd-89aa-e05105dbb0b6` |

这两轮未重现旧版 restart 超时，不代表已消除。未改生产控制、轨迹、物理模型、依赖版本和日志契约。未重新验证 REPLAY、人工操作、实体外设、实车、Windows 或 Linux。未部署。
