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

从当前任务工作区执行。Windows PowerShell 把 `./gradlew` 换成 `.\gradlew.bat`。真车、实体手柄和手动体验按[验收操作](acceptance.md)交接。

1. 从真实入口读到执行和退出，先看已有测试或日志。要定位现有故障且证据不足时才复现。
2. 在批准范围内实现并自查。迭代中有具体疑问才做最小检查，计入[同一份验收预算](spec-driven-development.md#验收预算)。
3. 实现稳定后按[测试计划和改动影响](#改动后跑哪些测试)集中验收。依据实际结果决定是否需要[排障或修正判据](spec-driven-development.md#验收标准与需求不符时)。修正后只复测受影响的结论。
4. [复核最终差异](git-workflow.md#合入前复核)，按[完成标准](spec-driven-development.md#完成标准)交付。写清总用时、能证明的结果和未验证的风险。

新增机构从 [模板](../reference/module-template.md) 复制到独立包，注入配置和 IO。装配入口注册设备、命令和灯效任务；机构类的硬件访问留在 IO。

**新增/修改 subsystem**：先读 [子系统 AGENTS](../../src/main/java/frc/robot/subsystems/AGENTS.md) 获取共用开发规则（目录与职责、周期与运行模式）。CTRE 设备/信号/请求设计与诊断按设备文档规则读 [CTRE 电机使用手册](ctre-motor-best-practices.md)；底盘生成/装配/轮组参数与标定回写、整车物理模型同步按设备文档规则读 [CTRE 底盘接入](ctre-integration.md) 或两文，在方案设计前完整读。

复测改过的代码时，停止自己持有的旧进程，从当前工作区按同一输入重跑。桌面入口用 Gradle 的 `run` 或 `simAcceptance`，由任务提供设备服务、可用的厂商 JNI 和 MuJoCo。IDE 调试时同样从 Gradle 的运行任务启动。

## 改动后跑哪些测试

先按[验收预算](spec-driven-development.md#验收预算)选能直接判定结果的检查。下列入口按需选用。

| 改动 | 本地怎样验 |
| --- | --- |
| 说明、规则、Skill | 核对差异、链接和实际入口。长期规则用一个适用任务和一个相邻反例走读。无需构建或整车 |
| 局部实现、算法或重构 | 沿调用检查职责和退出，跑覆盖实际行为的现有测试，如 `./gradlew :test --tests 'frc.robot.pathplanning.NavigatorTest'`。只查编译可用 `./gradlew :compileJava` |
| 跨模块、公共接口、构建或依赖 | 选下方 A 组，合并受影响的专项。需要验证打包或桌面 JNI 时保留相应构建检查 |
| 改动影响实际驾驶、机构联动或停车 | 优先选一个贯穿输入、执行和退出行为的[整车场景](acceptance.md#无人值守-sim)。如 `teleop` 已验证驾驶、接管和断连，就不再分别跑三次 |
| 输入记录、恢复或控制重算受影响 | 用能触发该行为的一份同版日志[回放](#回放)，可复用所选 SIM 的源日志。只查原始数据直接读日志 |

按实际风险保留必要的功能和安全回归。一个命令已覆盖的测试不单独再跑。需要追加用例时说明原证据漏了什么，例如正常升降不能证明复位超时会停止。不要把 [CI](#github-ci) 的所有任务再抄进本地计划。

### 普通测试如何分级

[Gradle](../../build.gradle) 的 `-PtestTier` 只筛选 `:test` 和 `:simulation:test`。需要分组时从下表选一条命令，均不启动整车。

| 要跑的范围 | 入口 |
| --- | --- |
| A 基础回归，含未标记的普通测试 | `./gradlew build :simChecks -PtestTier=required --continue` |
| A 加相关 C 专项 | 在上条命令加 `-Pspecial=drive,course` 等，多个标签用逗号合并 |
| A 加全部 C，复现 CI 构建任务 | `./gradlew build :simChecks -PtestTier=withSpecial --continue` |
| 仅 C 或仅 B 补充对照 | `./gradlew :test :simulation:test -PtestTier=special` 或 `./gradlew :simulation:test -PtestTier=advisory` |

`build` 包含格式检查、打包和物理库的 `check` 与 `passage`。`:simChecks` 单独检查驾驶站输入，`:simAcceptance` 单独跑整车，两者均不受分级过滤。省略 `-PtestTier` 会跑所选普通测试任务的全部分组，包括 B。

按行为选 C。底盘和辅助用 `drive`，寻路和地图用 `course`，相机和融合用 `vision`，位姿和灯效用 `state`，道具坐标用 `pieces`，机构和配电用 `mechanism`，车型和场地物理用 `world`。标签只决定普通测试范围，整车按本次需求单独选。

### 哪些测试值得提交

只保留能长期拦住真实功能退化或安全故障、且现有检查抓不到的用例。先尝试把关键断言并入同一场景。例如，电梯到位后又滑落，自动流程必须停止放行。普通故障回归默认进 A，确需专项条件才用对应的 `@Tag`。需要整车输入时按[场景分工](acceptance.md#增加场景或换项目)放置。

为理解实现做的中间值比对、参数扫描、临时探针和练习误差对照只留在会话内，不提交测试、脚本、日志或逐次结果。不要为这些检查新增生产接口或改变算法。若发现真实故障，保留能复现它的最小回归和影响结论的事实。

## GitHub CI

目标为 `main` 的 PR、推送到 `main` 和手动触发的 [CI](../../.github/workflows/ci.yml) 都执行同一套检查，包括纯文档、删除和改名。Ubuntu 26.04 x64、Temurin 25，两个任务使用不同的机器。

- **Build, physics and driver** 跑 `build :simChecks -PtestTier=withSpecial --continue`。本地准备[桌面物理工具链](workspace-setup.md#桌面物理库)。
- **Teleop simulation** 独立准备仿真，运行一次训练场 `teleop`。关闭相机画面流，保留成像、定位、接管和断连停车。
- **Build and test** 汇总。两个任务都成功才放行。失败先查最早出错的步骤，7 天内可从 Artifacts 下载已生成的 `test-results` 或 `teleop-results`。编译或下载依赖失败时可能还没有报告。

手动运行 [Extended checks](../../.github/workflows/extended.yml) 分别看原生摩擦对照、`arena-north` 和 `arena-tour`，结果不影响上述汇总。改动对应的摩擦模型或路线时仍须验证相关对照。两个工作流的超时按任务设置，均为 15 分钟。CI 没有对整个需求计时，也不会按改动自动挑选专项。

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
