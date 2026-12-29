# 开发入门

接到需求先核对现状，按[验收操作](acceptance.md)选择检查方法和输入来源。这样能区分输入、定位、控制和设备执行的错误，也能保留可复现的运行证据。本文是唯一开发主流程；运行、观测和数据判读本身不触发 review，只在持久改动、目标或范围变化时走 [spec 流程](spec-driven-development.md)。

## 改动前先分类

代码、测试、文档、配置、依赖、脚本、生成资产或重构都先按 [spec 驱动开发](spec-driven-development.md) 分类。[先找当前任务](spec-driven-development.md#先找当前任务)，再按 [Git 规范](git-workflow.md#spec-与分支的关系)准备工作区。Full / Lite 维护同一份 spec，当前方案获用户批准后实施。Fast path 说明范围、任务和理由后直接实施。

新电脑首次搭建见 [工作区搭建](workspace-setup.md)，环境依赖见 [环境与依赖](environment.md)。

## 从方案到实现

开发、重构和修复时，用 [frc-design-review](../../.agents/skills/frc-design-review/SKILL.md) 做日常自查。提方案前先读模块规则、[软件设计](software-design.md#设计自查)和[代码风格](code-style.md)。从使用者遇到的问题追到现有实现，按[任务深度](spec-driven-development.md#设计与维护的深度)说明缺什么、谁负责、改哪里。

**写代码时从调用处往下读。** 先让人看懂选择了什么动作、要传什么、失败后怎么办，再展开计算。要加一层或多存一份状态时，先试着拿掉它。若调用方仍然清楚，也没有遗漏责任，就直接用现有入口。

**实质改方案或恢复上下文时**，先把最新反馈和原需求、当前方案、实际改动对上。重新打开这次决定涉及的规则，确认哪些约束仍然有效，再接着写。沿用没变的结论，无需每轮重读全部文档。关键变化按[修订规则](spec-driven-development.md#4-修正与再评审)处理。

### 从一处反馈找同类问题

先说清这处为什么难用或容易出错。用同一行为、调用关系或写法在全项目找同类位置，再读调用方分辨影响。例如反馈“改一个目标得改两处”，就查目标的定义、映射和使用处。两个入口引用同一个值可以保留，另抄坐标才会造成两处维护。

只改范围内确有收益的地方。在原方案或交付说明里简述查了哪里、改了什么、相似处为什么保留。超出范围的发现单列。涉及长期约定、工具或使用方式时，按[文档维护规则](../AGENTS.md)同步。

## 主流程

按任务影响选择下列运行与取证步骤。纯文档调整可用入口走读和链接检查。以下命令从当前任务工作区执行，Windows PowerShell 把 `./gradlew` 换成 `.\gradlew.bat`。它们不替代前面的需求与 review 流程。需要新驾驶输入时默认无窗口运行。只查历史数据直接读指定日志。真车、实体手柄和手动体验按[验收操作](acceptance.md)交接。

| 顺序 | 阶段 | 入口 | 结果 |
| --- | --- | --- | --- |
| 1 | 基线复现 | 按任务选择构建、已有测试或 `./gradlew simScenarios` 中的相关场景 | 记录改动前的行为和复现条件 |
| 2 | 实施与自查 | 按方案改模块，按需同步 Sim IO。从调用处复核正常流程、失败和清理 | 改动在批准范围内，布局调整同步到原方案 |
| 3 | 标准检查 | [必跑与相关专项](#改动后跑哪些测试) | 格式、编译、测试、打包和遥控整车通过，桌面可加载 JNI |
| 4 | 运行 | 如 `./gradlew simAcceptance -Pscenario=elevator` | 按影响范围验证正常行为与相关反例，保留当次命令、源日志和断言 |
| 5 | 观测分析 | 读 NT / `.wpilog`（见 [日志契约](../reference/logging.md)） | 取实际数据判断行为，区分输入/定位/控制/设备 |
| 6 | 修复重试 | 异常交定位，最小修复后回第 3 步 | 异常消失且无回归 |
| 7 | [合入前复核](git-workflow.md#合入前复核) | 从实际调用[复核设计与命名](software-design.md#按最终改动复核)，逐文件清理后复测 | 在原结果中记录实际阅读路径与取舍，发现偏差按 spec 流程处理 |
| 8 | 交付 | 完成[带图验收报告](acceptance.md#带图验收报告)或 Fast 交付说明 | 区分普通测试、仿真、实车与各平台，未跑不填通过 |

新增机构从 [模板](../reference/module-template.md) 复制到独立包，注入配置和 IO。装配入口注册设备、命令和灯效任务；机构类的硬件访问留在 IO。

**新增/修改 subsystem**：先读 [子系统 AGENTS](../../src/main/java/frc/robot/subsystems/AGENTS.md) 获取共用开发规则（目录与职责、周期与运行模式）。CTRE 设备/信号/请求设计与诊断按设备文档规则读 [CTRE 电机使用手册](ctre-motor-best-practices.md)；底盘生成/装配/轮组参数与标定回写、整车物理模型同步按设备文档规则读 [CTRE 底盘接入](ctre-integration.md) 或两文，在方案设计前完整读。

复测改过的代码时，停止自己持有的旧进程，从当前工作区按同一输入重跑。桌面入口用 Gradle 的 `run` 或 `simAcceptance`，由任务提供设备服务、可用的厂商 JNI 和 MuJoCo。IDE 调试时同样从 Gradle 的运行任务启动。

## 改动后跑哪些测试

**迭代时**可以先编译或跑相关小测试。例如改 Java 主程序后用 `./gradlew :compileJava`，再从入口[复核实际改动](software-design.md#按最终改动复核)。及时验证有疑问的行为，连续调整写法时无需每轮跑整套验收。

**实现稳定后集中验收。** 代码交付或提交前，先跑必需的普通测试、物理样车和驾驶站输入，再独占 5810 端口跑[遥控整车](acceptance.md#无人值守-sim)。按下表和测试计划补齐专项、整车场景和回放。验收后又改了代码，重跑受影响的检查。相关专项可在第一条同时选。`build` 包含物理库的 `check` 和 `passage`。

```sh
./gradlew build :simChecks -PtestTier=required --continue
./gradlew --max-workers=1 simtestClasses :simulation:buildPhysics
./gradlew --max-workers=1 :simAcceptance -Pscenario=teleop -Pworld=practice -Dfrc.sim.vision.streams=false --no-build-cache
```

| 改动涉及 | 在第一条加 `-Pspecial=` | 补看[整车场景](../reference/verification-scenarios.md) |
| --- | --- | --- |
| 底盘、手柄、辅助、标定和生成 | `drive` | 接管、断连、响应或辨识中止 |
| 寻路、跟随、地图与共享反馈 | `course` | 菜单、过门、拒绝、取消、实际值与同版回放 |
| 相机、场地标签和融合 | `vision` | 成像、装偏和运动定位 |
| 位姿读取、显示和灯效 | `state` | 预测、分区、租期和恢复 |
| 道具、场地坐标和相关日志 | `pieces` | 原始坐标、清空、回放 |
| 电梯、配电、机构和上层流程 | `mechanism` | 复位、跨模式耗电和保护 |
| 车体、设备、场地、接触和物理库 | `world` | 对应实体、坡道、轮胎和持续运行 |

按实际调用合并选项。改跟随与驾驶接管加 `-Pspecial=drive,course`，改位姿融合加 `-Pspecial=drive,vision,state,pieces,course`。轮径、装配几何另加 `world`。脚本、配置、测试和夹具按所属功能选。涉及公共入口、构建、依赖或范围不明时把第一条换成 `./gradlew build :simChecks -PtestTier=withSpecial --continue`。整车专项和相应的回放仍要另跑。

- 无参数 `./gradlew build :simChecks` 跑全部普通测试，含补充对照。单跑专项用 `./gradlew :test :simulation:test -PtestTier=special`，单跑补充对照用 `./gradlew :simulation:test -PtestTier=advisory`。`:simChecks` 只检查驾驶站输入。
- 普通 JUnit 方法默认必跑。只在确实需要专项条件时用对应的 `@Tag`。真实故障回归留在必跑组。整车测试启动控制程序，核对本次日志，沿用[场景分工](acceptance.md#增加场景或换项目)。

决定是否长期保留测试，先说出它能拦住哪种回归。例如电梯请求已成功、机构随后离开目标，测试应能抓住把“曾经成功”误当作“现在就绪”的改动。只为这次改写比对中间值，保留验证结果即可。已有场景能发现同一错误时，优先复用，不为测试另造生产接口或框架。

## GitHub CI

目标为 `main` 的 PR、推送到 `main` 和手动触发的 [CI](../../.github/workflows/ci.yml) 都执行同一套检查，包括纯文档、删除和改名。Ubuntu 26.04 x64、Temurin 25，两个任务使用不同的机器。

- **Build, physics and driver** 跑 `build :simChecks -PtestTier=withSpecial --continue`。本地准备[桌面物理工具链](workspace-setup.md#桌面物理库)。
- **Teleop simulation** 先编译再按上面的命令跑训练场遥控。关闭相机画面流，保留成像、定位、接管和断连停车。
- **Build and test** 汇总。两个任务都成功才放行。失败先查最早出错的步骤，7 天内可从 Artifacts 下载已生成的 `test-results` 或 `teleop-results`。编译或下载依赖失败时可能还没有报告。

手动运行 [Extended checks](../../.github/workflows/extended.yml) 分别看原生摩擦对照、`arena-north` 和 `arena-tour`，结果不影响上述汇总。改动对应的摩擦模型或路线时仍须验证相关对照。

## Sim IO 实现与仿真验收

真实控制代码在 SIM 中经调度器驱动 Sim IO 获得传感器输入并执行输出（能力见 [仿真验证场景](../reference/verification-scenarios.md)）。**只有 IO 契约或功能变化时才需要同步对应 Sim IO**，纯算法改动可复用现有 Sim IO：

- **改 IO 契约或设备**时同步生产读写端和[模拟接线](../../simulation/README.md)。底盘用 `DriveIOSim` 提供 Phoenix 端口，视觉由 `VisionAssembly` 交出同一台相机。改动传感器形状后，核对原始批次和回放。
- **改算法**时复用同一套设备。增益、融合和跟随参数在机器人代码中修改。相机实际安装、磨损和负载在仿真中修改，不能用同一个选项同时改变被测控制。
- **改标称机械参数**时同步 Choreo 输入，核对编辑点和约束并复跑。仅调整实际磨损、假设载荷或控制增益时保留标称模型作为对照。

验收写「如何启动 SIM、如何提供/触发输入、看什么数据、怎样判定、证据是什么」。验收寻路时先给出独立的预期终点，再记录 `Simulation/GroundTruth`（机身位置与航向）与 `RobotState/Pose/FusedPose` 各自对预期的误差。需要扩展测试时按[场景分工](acceptance.md#增加场景或换项目)选择位置。普通测试辅助，不能用编译通过替代仿真行为。自动、驾驶接管和电梯场景见 [仿真验证场景](../reference/verification-scenarios.md)。

REAL/SIM 仿真职责与验收边界见 [子系统 AGENTS 仿真边界节](../../src/main/java/frc/robot/subsystems/AGENTS.md#仿真边界)。

## 回放

清除 `HALSIM_EXTENSIONS`，按[回放步骤](acceptance.md#读日志或回放)运行 AdvantageKit 原生 REPLAY，命令是 `AKIT_LOG_PATH=<源日志> ./gradlew run`，源日志原始输入由 `Logger.processInputs` 恢复，控制重算，产出 `_replayed` 日志。

REPLAY 不要与 SIM 并行启动——Robot 超类会启动 NT4 服务（端口 5810），并行会冲突；先停 SIM 再跑 REPLAY。

按[日志契约](../reference/logging.md)比较输出，需要画面时用 AdvantageScope 查看。源日志 `/RealOutputs/` 与回放 `/ReplayOutputs/` 同名字段可对应。实车日志获取与匹配见 [frc-observe](../../.agents/skills/frc-observe/SKILL.md)。

硬件参数改 corvus 标准输入后重新生成。物理模型变化后在官方 Choreo 更新模型并复跑实际任务；PathPlanner 和独立仿真直接使用 Java 模型，不维护中间配置文件。技术调研方法见 [调研指南](research.md)。

## 独立代码审查（仅手动触发）

只有用户明确要求 Code Review 时才启动，例如“请独立审查这次改动”或“帮我 review 这个 PR”。开发完成、验收通过、提交代码或创建 PR 都不触发独立审查。日常自查和验收照常进行。

- **一人一轮，最多两分钟。** 用新上下文启动一名未参与实现的子 Agent，说明目标、验收条件、工作区路径、适用规则和审查范围。只读指定改动和必要的相邻代码，优先看最容易出错的路径，不重跑验收、不再委派。
- **只报有证据的错误、回归、安全风险或验收误判。** 每条用一句话说明位置、触发条件和实际影响。略过风格偏好、假想扩展和无关旧问题。没有发现就回“未发现需要修复的问题”，立即结束。
- **报告后结束。** 审查者不可用或超时，说明未完成和已知风险。用户只要求审查时，不改代码、不自动复审。
