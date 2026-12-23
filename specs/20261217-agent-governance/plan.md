# 设计与实施

## 从队员的问题找入口

| 下次要改什么 | 预计先打开哪里 | 决定和边界 |
| --- | --- | --- |
| 增加或撤销一条长期规则 | [根规则](../../AGENTS.md) → [文档维护](../../docs/AGENTS.md) | 主文维护完整规定，任务入口、Skill 和模板指向主文。检查应命中和不应扩大的路径。 |
| 对同一交付补充要求 | [spec 流程](../../docs/guidance/spec-driven-development.md#先找当前任务) → 当前 `spec.md` | 先按目标、分支与 PR 找原任务，再同步受影响的文件。需要重新确认时在原目录修订。 |
| 判断是否拆类、如何命名 | [软件设计](../../docs/guidance/software-design.md)与[代码风格](../../docs/guidance/code-style.md) | 先根据阅读问题预测文件，再对照同级先例、状态归属、依赖和下一次变化。Fast 简述，Lite 交代局部取舍，Full 推演边界。 |
| 请人独立审查代码 | [开发入门](../../docs/guidance/development.md#独立代码审查仅手动触发) | 只有用户点名才触发。一名独立审查者、一次、最多两分钟，只报可验证的实际风险。 |
| 交付验收报告 | [带图验收报告](../../docs/guidance/acceptance.md#带图验收报告) → [版本管理范围](../../docs/guidance/git-workflow.md#版本管理范围) | 在 AdvantageScope 打开本次日志，对准决策时刻截图。多轮结果另列在表中。任务的 `assets/` 只放正文引用的截图。 |
| 加一个工作站工具 | [环境清单](../../docs/guidance/environment.md#41-完整工作站) → [安装与核实](../../docs/guidance/workspace-setup.md#ascope-cli) | 区分完整搭建、单独编译和观测补装。已有 setup 和 observe 入口读取清单，不另抄工具版本。 |

根导航按任务分发，架构说明数据关系，模块规则保留局部硬约束。维护全局状态清单、视觉筛选顺序、定位导读和 Commands v3 的绑定归属时先对照实际调用。示例与生产代码分开。

## 从一次操作走到实际结果

1. [README](../../README.md) 和 [frc-run](../../.agents/skills/frc-run/SKILL.md) 指向[验收指南](../../docs/guidance/acceptance.md)。要新行为时选场景，只查历史则直接读日志。实车由现场人员连接机器人与外设、操作 FIRST DS 并启停程序。人工 SIM 只选本机 DS 加真手柄或 SimGUI 加虚拟输入之一。
2. [Gradle 接线](../../gradle/simtest.gradle) 复用 GradleRIO 的桌面 JNI。拒绝混用输入、回放、无效参数和端口冲突。每次分配新证据目录，启动有超时的独立 JVM，生产入口和普通构建保留原行为。
3. [SimMain](../../src/simtest/java/frc/robot/SimMain.java) 仅在桌面 SIM 启动生产 Robot。[SimScenario](../../src/simtest/java/frc/robot/SimScenario.java) 一处登记名称、操作和每次使能的检查。按 `src/main`、`src/test` 的小写先例，整车源集用 `src/simtest`，从部署 jar 的源码备份排除。
4. [SimSession](../../src/simtest/java/frc/robot/support/SimSession.java) 在仿真周期末推进步骤，按真实反馈等待就绪。切换步骤时写两个端口的完整状态，等待期间每周期提交一次。禁用时回中，收尾断开，保留失败。只操控模拟外部输入，不直调业务命令或改物理真值。
5. [RobotBehaviorTest](../../src/simtest/java/frc/robot/RobotBehaviorTest.java) 在另一个 JVM 读取本次原始日志。[SimLog](../../src/simtest/java/frc/robot/support/SimLog.java) 负责来源、必需字段和使能分段。按业务核对输入、请求、实际运动和禁用后的退出。启动失败、证据缺失与行为不符分别报告。

## 下一次变更应停在哪里

- **换队伍或手柄。** 带走 [SimDriver](https://github.com/yuhao1118/frc-2027/blob/f994f93484612411c4ef3bc5ace1802474fb1492/scripts/sim/common/SimDriver.java)、[GamepadState](https://github.com/yuhao1118/frc-2027/blob/f994f93484612411c4ef3bc5ace1802474fb1492/scripts/sim/common/GamepadState.java) 和[匹配年度的实现](../../scripts/sim/README.md)。前者负责模式、站位、端口 0–5、发包与断开。每个端口用不可变快照表达完整输入，硬件编号留在年度适配。项目名称、路线、机构、日志和通过条件留在使用方。
- **电梯要升多高。** [elevator](../../src/simtest/java/frc/robot/elevator/) 内按键、就绪和故障退出看 ElevatorScenario，高度和停稳看 ElevatorChecks。接管和断连归 [drive](../../src/simtest/java/frc/robot/drive/)。增加一种业务场景只需对应动作、判据和一次登记，输入协议和 Gradle 不动。
- **弧线要停在哪里。** [AutoChecks](../../src/simtest/java/frc/robot/auto/AutoChecks.java) 按任务独立给出蓝方预期。先核对报告目标，再用同一预期检查估计位姿、速度与稳定时长。真值单列。取消不要求到达终点，重跑的第二次使能重新判断。
- **多个模块要共用同一个解。** 先沿实际调用判断是否需要共享。若确需同拍读取，按 [robotstate](../../src/main/java/frc/robot/robotstate/AGENTS.md) 由生产方发布一次，其他模块只读。新增目标无需顺带改硬件 IO。此处仅作设计推演。
