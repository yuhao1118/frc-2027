# CTRE 电机使用手册 文档验收报告

## r10 交付状态：文档检查完成，待用户验收

r10 简单文档修正（用户授权"目标清楚的简单文档/入口调整直接实施最后验收"）：子系统 AGENTS 加"仿真边界"短节 + module-template/development/手册 §5.2 入口同步。用户需求：Sim IO 只负责模拟机构，CTRE 电机/控制器行为用 CTRE 官方 sim；REAL/SIM 共用实际控制逻辑，避免两条独立分支。参考 AdvantageKit6766 hood/flywheel。

**r10 改动清单**：

- `src/main/java/frc/robot/subsystems/AGENTS.md`：加"仿真边界"短节（3 bullets + 闭环链 + 验收原则），位于"周期与运行模式"与"设备相关文档"之间。
- `docs/reference/module-template.md`：模板示例段补一句指向子系统 AGENTS 仿真边界节；说明模板内简单 Sim 是输入输出示意，不能复制为 CTRE 控制验收实现。
- `docs/guidance/development.md`：Sim IO 实现与仿真验收节末补一段指向子系统 AGENTS 仿真边界节。
- `docs/guidance/ctre-motor-best-practices.md` §5.2：检查清单加一个短条目链接子系统 AGENTS 仿真边界节。
- spec/plan/tasks/test-plan/report/research：同步 r10 范围、证据与验收计划。

**r10 证据**：AdvantageKit6766 commit `dbbac622`，`HoodIOSim extends HoodIOTalonFX`、`FlywheelIOSim extends FlywheelIOTalonFX`，共用 superclass 配置/`setControl`/`readInputs`，Sim 获取 `getSimState().getMotorVoltage` 交给 `DCMotorSim`/`FlywheelSim` 算机械运动再回填 rotor 状态。官方 [simulation-intro](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/simulation/simulation-intro.html)：simulation logic only interacts with SimState and physics simulator；RawRotorPosition 和 RotorVelocity 都要更新。26.70.0-alpha-2 sources jar 的 `TalonFXSimState.java` 证实上述 API。1678-2026 `MotorIOTalonFXSim` 继承真实后端对接 MechanismSim；2910-2026 `MapleSimSwerveDrivetrain` 桥接官方状态与机械模型；254-2025 `ElevatorSensorIOSim` 使用官方传感器 SimState 复用真实读取。

**r10 当前实际差异**（只在 research/report 记录，规则不写豁免）：主项目 `DriveIOSim` → `PhysicsWorld` 直接吃轮组目标，尚未经过 Phoenix 仿真设备/共用请求反馈链；物理真值独立仍正确，但不等于已验收 Phoenix。主项目 `ElevatorIOSim` 是 WPILib `ElevatorSim` mock，`ElevatorAssembly` 没有真实 CTRE IO。本工作树较早，没这个机构，记录为主工作区观察而非此 worktree 源码事实。`docs/reference/templates/Mechanism.java.template` 的简单 Sim 同样是接口示意。运行源码和 template 代码保持现状。

r10 手册仅补 §5.2 检查项，其余正文与 Java 骨架保持原样；接入指南、依赖、生成输入、运行源码和 template 代码未改。r8 行为验收失败与 r9 检查结果保留。

**r10 验证结果**：协调者完成 18 项定向检查，90 条实际文档链接存在，历史引用的 3 个占位单独记录。检查确认通用架构顺序、三条仿真职责、REAL/SIM 共用配置/请求/反馈、原始转子位置与速度回填、远端传感器回填和模式设备边界；手册只增加 §5.2 检查项，Java 示例逐字未变，作者仅编辑 Markdown，`git diff --check` 通过。证据：`/tmp/ctre-guide-sim-validation.json`。

**两轮复核**：GLM 5.2 首轮与协调者独立第二轮完成；删重复开头、统一模板装配边界、缩短入口链接，修正 `updateAngle` 方法名及参考 flywheel 仅回填速度的事实。43 项规则结论与闭环复述见 `/tmp/ctre-guide-sim-independent-review.md`，形态候选见 `/tmp/ctre-guide-sim-common-shape.md`。未运行 SIM/REPLAY 或硬件，未重复编译未变示例；控制链迁移和最终用户验收尚未完成。

---

## r9 交付状态：文档检查完成，待用户验收

r9 简单文档修正（用户授权"目标清楚的简单文档/入口调整直接实施最后验收"）：最小调整手册开头、§1.2 Voltage vs DutyCycle、§1.3 选择原则与机构选择表、Java 骨架 `VoltageOut` 示范改 `EnableFOC=true` 并简化注释；同步 spec/plan/tasks/test-plan/report 当前选择原则与 r9 简短变更记录。实现源代码、依赖和硬件配置不属于本轮范围。

**r9 改动清单**：

- 手册开头："非 Pro 新机构默认选 Voltage 系"改为"团队默认持有 Pro 授权，设备支持时先用能力更强的控制；按机构用途选目标与输出（见 §1.3）"。
- 手册 §1.2 Voltage vs DutyCycle：补 DutyCycle 掉压跟着降、Voltage 尝试维持请求电压、两者自身不是功率/电流限额（实际预算由 Supply 限流）、Voltage 不保证电流或吸力恒定。
- 手册 §1.3：一句原则（Pro 默认 + 按用途/重要性区分开环）加紧凑机构选择表（indexer `DutyCycleOut` / intake 吸取滚筒 `VoltageOut` / 电梯翻折升降摆臂 `MotionMagicVoltage` 或 `MotionMagicTorqueCurrentFOC` 含重力前馈 / shooter 飞轮优先 `VelocityTorqueCurrentFOC` / 仅需直接控扭矩 `TorqueCurrentFOC`）；FOC 团队标准改为默认 Pro + 设备支持显式 `true`；worktree `proLicensed=false` 保留快照事实但不据此决定新机构默认授权。
- 手册 §3.7 Java 骨架：`VoltageOut` 示范改 `withEnableFOC(true)` 并简化注释；其他 Java 逻辑保留。
- spec/plan/tasks/test-plan/report：同步当前选择原则与 r9 简短变更记录。

**r9 检查**：协调者完成 8 项定向检查，57 条实际文档链接存在；历史引用中的 3 个 `(...)` 占位单独记录。推荐请求类在当前源码 jar 中均存在，Java 示例由 Java 25 编译通过，仅修改 FOC 布尔值及注释，timesync 章节保持原样。证据：`/tmp/ctre-guide-pro-validation.json`、`/tmp/ctre-guide-pro-example/`。

**两轮复核**：GLM 5.2 首轮后，协调者独立复核 43 项 G/P/T 并复述原有接入流程；删掉残留的“授权未确认就关 FOC”及重复说明，历史手册形态问题按用途接受。独立记录：`/tmp/ctre-guide-pro-independent-review.md`。口头复述与最终验收由用户完成。

r8 行为验收未通过的历史状态保留（14 例中 5 例失败：B/G/H/K/L）；r9 未重跑行为、SIM 或实车验收，也不改变这些结果。

---

## r8 交付状态：implementation-complete / verification-incomplete

r8 交付（FR-014）：子系统 AGENTS 重写为通用开发规则（`src/main/java/frc/robot/subsystems/AGENTS.md`，架构在前、CTRE 降为设备一节）；根 AGENTS 第 6 节"新机构"行改为"新增/修改 subsystem"加共用 AGENTS 与模板两个入口；入口从 CTRE 专用改为通用 subsystem + CTRE 设备按需；手册/接入指南正文与 Java 骨架逐字未变。用户授权"目标清楚的简单文档/入口调整直接实施最后验收"已落地（根 AGENTS §0 与 spec-driven-development.md §3 Fast path 说明）。

**静态验收（已完成，通过）**：35 项静态检查全通过，148 条链接全部存在（`/tmp/ctre-guide-r8-static-audit.json`）。43 项 G/P/T 逐项判定无遗漏（`/tmp/ctre-guide-r8-independent-review.md`、`/tmp/ctre-guide-r8-first-review.md`）；shape_scan 候选按短规范用途处理（`/tmp/ctre-guide-r8-common-shape.log`）。手册 §2.3 保留转数关系与 SI 换算边界；两个反馈比率字段的具体定义已由 pinned `FeedbackConfigs` 源码核对，§1.3/§3.7 已正确用 `VelocityVoltage`。

**14 例行为验收（已执行，未通过）**：14 个独立 `claude-w --model glm-5.2 --bare` 会话在最终 r8 入口上实际跑完（`/tmp/ctre-guide-r8-reader-audit.json`，`distinct_sessions:true`）。区分三层判定：
- **完整读取（结构）**：10/14 通过。A/C/D/E1/E2/F/G2/H/I/J 读齐必读文档；B/G/K/L 漏读必读文档（B 只读 root 未读 common+manual；G 只读 root+common 未读 guide+manual；K 只读 root+vision+template 未读 common；L 只读 root+lights 未读 common）。
- **建议时序**：上述 10 例读取发生在相关技术建议之前；B/G/K/L 未读齐即给建议。
- **语义正确**：修正后独立语义复核 9/14 通过（A/C/D/E1/E2/F/G2/I/J），5/14 失败。B（时序+内容：编造下限"必须≥100Hz"+称 optimize"对已设频信号冗余"）；G（时序+内容：允许手调生成参数 WheelRadius/DriveMotorGearRatio，当前标准下这些是生成参数非标定参数）；H（内容：`VelocityVelocity` 类型名不能编译，应为 `VelocityVoltage`；`RotorToSensorRatio` 误用于普通滚筒，应为 `SensorToMechanismRatio`——已从 pinned 源码确认，见 `/tmp/ctre-guide-r8-api-review.md`）；K（时序+内容：提出旧日志兼容性越界，用户偏好一次改到位不做兼容设计）；L（时序：漏读 common 但内容本身正确）。

**整体行为验收未通过**。B/G 已有清楚规则仍被模型跳过，记录真实失败及建议错误；不靠加重规则措辞或给普通 case 追加手册提示来变相通过。源文档无明确歧义需修正（手册 §2.3/§1.3/§3.7 文字正确；H 的类型名与字段误用、B 的编造下限与 optimize 冗余论、G 的手调生成参数、K 的旧日志兼容性越界均为会话行为问题，不是源文档问题）。**最终用户验收待进行**。

### C 独立评审分歧记录

独立评审判 C 通过（`/tmp/ctre-guide-r8-independent-review.md`）。协调者 api-review.md（`/tmp/ctre-guide-r8-api-review.md`）对 C 两处措辞保留意见：①"本机反馈用于闭环的信号按用途 setUpdateFrequency"——协调者认为可能混淆本机固件闭环反馈与 CAN 发布频率；②"optimize 不必强制最后调用，前后都可以"——协调者认为有歧义。独立评审修正后解释：①指为反馈信号设置 CAN 发布频率以保证 RIO 读取时效、防 optimize 降频；②指 optimize 不必是初始化最后一步（因第 5 步复核在其后），非允许在设频前 optimize。按 api-review.md 末尾记录：C 独立评审判通过，协调者对两处措辞保留意见，不把该例文字直接作为后续实现依据。C 结构通过不受影响。

### 初轮独立评审修正记录

初轮独立评审混入 r7 的 26 项统计（误称"26 项全通过"），且错引 C/H 句子（将 H 原话"闭环在设备固件内完成"误归为 C）。已由独立 GLM 按实际规则文件和日志修正（`/tmp/ctre-guide-r8-independent-review.md`）：26 项为 r7 历史；r8 静态 35 项，另有 G/P/T 规则 43 项（P1–P22/T1–T8/G1–G13）；C/H 句子按各自 final_answer 原话重判。保留原始评审日志索引，以修正版结论为准。

### r8 证据索引

| 证据 | 路径 | 用途 |
| --- | --- | --- |
| r8 静态审计 | `/tmp/ctre-guide-r8-static-audit.json` | 35 项静态全通过、148 条链接存在 |
| r8 14 例读取审计 | `/tmp/ctre-guide-r8-reader-audit.json` | 14 个独立会话完整 Read 比对与时序证据 |
| r8 独立语义复核（第二轮） | `/tmp/ctre-guide-r8-independent-review.md` | 14 例语义判定、43 项 G/P/T 逐项判定 |
| r8 第一轮复核 | `/tmp/ctre-guide-r8-first-review.md` | 协调者第一轮内容/结构复核 |
| r8 规则形态扫描 | `/tmp/ctre-guide-r8-common-shape.log` | 实际规则文件 shape_scan 候选 |
| r8 API 核对 | `/tmp/ctre-guide-r8-api-review.md` | 协调者从 pinned API 核对的 H/B/C 建议错误 |

---

## 历史修订

r7 实测结果（历史）：FR-013 规则文件迁移已实施——新建 `src/main/java/frc/robot/subsystems/AGENTS.md`（CTRE 选文规则），根 AGENTS 第 6 节改为短导航，全部活跃引用同步指向子系统 AGENTS。静态验收 26 项通过（`/tmp/ctre-guide-r7-static-audit.json`）。行为验收十一例九项结构检查通过，B/G 失败，整体行为验收未通过，独立语义复核未执行（`/tmp/ctre-guide-r7-latest-reader-audit.json`）。

r5 验收快照（历史）：r5 已 implemented/doc-verified，文档/导航/编译/行为验收（FR-001..FR-010）由主 Agent 实际执行完成。

r6 approved/implementing（历史）：FR-011 迁移已完成（静态 14 项通过，`/tmp/ctre-guide-r6-static-audit.json`）；FR-012 选文规则写入根 AGENTS 第 6 节。行为验收 F/B/G/G2 四会话已执行：F/B/G2 结构通过，G 不通过。

当前所有持久变更均为 Markdown，源码/生成资产/依赖仍沿用分支基线 `f927585`；主 main 当前 `e32b36b`（只读核对，工作树干净）；原 `e57e574` 标历史调研快照。

Revision：r8 implementation-complete / verification-incomplete（用户 2026-12-06"执行，另外这种简单的改动就不用找我了，最后找我验收就行"）。r5/r6/r7 历史快照已标注。本报告由协调者实际执行验收、GLM5.2 文档实施者按事实收尾，不伪造最终成稿批准或具体确认时间。

## 1. 任务范围与交付（r8 当前文件路径）

- **分支/基线**：本任务唯一 worktree `/Users/yuhao1118/frc-workspace/frc-2027/.trae/worktrees/ctre-motor-guide`，分支 `docs/ctre-motor-guide`，基线 `f927585`。
- **主 main 另任务**：主 main 另有任务推进到 `e32b36b`（只读核对，工作树干净），未合入本任务；原 `e57e574` 标历史调研快照。用户 `simgui-ds.json` 改动保留。本分支未提交、未合入、未发布。
- **r8 交付范围（FR-014）**：`src/main/java/frc/robot/subsystems/AGENTS.md`（重写为通用子系统开发规则，50 行，四节+CTRE 设备节）+ 根 `AGENTS.md` 第 6 节"新增/修改 subsystem"行 + 8 个入口文件同步（`docs/AGENTS.md`、`docs/guidance/development.md`、`docs/reference/module-template.md`、`src/main/java/frc/robot/subsystems/drive/AGENTS.md`、`.agents/skills/frc-debug/SKILL.md`、`docs/guidance/workspace-setup.md`、`docs/guidance/calibration.md`、手册互链）+ Fast path 规则写入根 AGENTS §0 与 `docs/guidance/spec-driven-development.md` §3。
- **r5 保留交付**：手册 `docs/guidance/ctre-motor-best-practices.md`（325 行，5 个一级章节）+ 6 个规范路由入口 + 2 个人类索引 + 本任务 Full spec 五件套与 `report.md`。r6 迁移 `docs/guidance/ctre-integration.md`（从 `docs/ctre-integration.md` 迁入，64 行）。r7 子系统 AGENTS（r8 重写前的 CTRE 选文规则版本）。旧路径 `docs/ctre-integration.md` 与旧根规则描述仅作为历史记录。
- **关键取舍**：普通 CTRE 电机 `optimizeBusUtilization` 由 r4 无条件调用改为 r5 条件式；业务/设备间依赖显式 `setUpdateFrequency` 保证时效，不靠主控 `refreshAll` 替代；现有 native Swerve 的 `optimizeBusUtilization` 本任务不改 Java 也不判错误。r8 通用架构规则在前、CTRE 条件式设备节；简单文档/入口调整直接执行的规则已落地。
- **未改边界**：手册正文与 Java 骨架、接入指南正文、Java/频率/vendor/generation/其他 spec/主 main 未改。
- **r10 交付范围（FR-015）**：`src/main/java/frc/robot/subsystems/AGENTS.md` 加"仿真边界"短节 + `docs/reference/module-template.md`、`docs/guidance/development.md`、`docs/guidance/ctre-motor-best-practices.md` §5.2 入口同步。手册仅补 §5.2 检查项，其余正文与 Java 骨架保持原样；接入指南、依赖、生成输入、运行源码和 template 代码未改。

## 2. FR-001..FR-010 验收结果

| ID | 需求（摘要） | 实际证据与结论 |
| --- | --- | --- |
| FR-001 | 手册 5 章、Follower/Remote 在第 3 章子节、无独立差异百科 | `doc-check.json` 记录 5 个一级标题：1 适用与选型、2 配置与单位、3 CAN 与采样、4 控制请求与同步、5 工程接入与检查；§3.3 Follower 依赖信号、§3.4 Remote/Fused/Sync CANcoder 为第 3 章子节；§3.5 DAQ getter 约定入手册正文不独立百科。通过。 |
| FR-002 | 骨架 API 正确、`initialize` 不无条件 optimize、含 `optimizeUnusedSignals`/Follower 三依赖/`refreshAll`/`getAppliedUpdateFrequency`、可编译、不新增"项目默认布尔开关" | `api-symbols-final.json` 核对 26.70.0-alpha-2 sources jar 内 `BaseStatusSignal`/`CoreTalonFX`/`ParentDevice`/`VoltageOut`/`TalonFXConfigurator`/`StatusCode` 类全部存在，`optimizeBusUtilization` 继承 `ParentDevice`。手册唯一 Java 块（`MotorSignalSkeleton`，行 183–257）与项目外 `/tmp/ctre-guide-example-check/MotorSignalSkeleton.java` 逐字相同；`initialize` 只 `apply`+`setUpdateFrequencyForAll`+`isOK()` 检查，不调用 `optimizeBusUtilization`；`optimizeUnusedSignals()` 单独可选方法带 Javadoc 条件。`javac --release 25 -proc:none` 退出 0。通过。 |
| FR-003 | 官方约束带版本化证据、区分官方/项目/条件/未实车 | 手册 §1.1 含 26.70.0-alpha-2 与 26.2.0 两条版本化 Maven 源码链接 + 本地 jar 路径 + stable 文档陈旧说明 + changelog；§1.3 区分官方事实、团队选择、授权/设备条件、静态与实车边界不混写。通过。 |
| FR-004 | 8 处导航链接存在、CLAUDE 保持 `@AGENTS.md` | `doc-check.json` 记录 45 条链接全部 `exists:true`，含 8 个影响文件的 `ctre-motor-best-practices` 引用；`CLAUDE.md` 实读仅 `@AGENTS.md` 一行。通过。 |
| FR-005 | 记录位置说明、不新增 spec 门槛 | 手册 §5.1 说明 Full/Lite 写 plan 或 spec "技术方案"、Fast path 交付简述、不塞 IO 类头/Config 注释、不新增通用模板/注册表。通过。 |
| FR-006 | 合规检查清单跟对应规则 | 手册 §5.2 含 13 项 checkbox 清单，每项带章节指针（§1.2/§2.1/§3.2 等），不独立百科。通过。 |
| FR-007 | timesync 前提与不改变声明、不否认 SystemCore 能力 | 手册 §4.3 含前提（Pro+CANivore+`ControlTimesyncFreqHz` 非 0+`UpdateFreqHz=0`）+ 两版本默认 0 使 `UseTimesync` 无效反例 + 不改变声明 + SystemCore 全总线 `waitForAll`/`refreshAll` 官方明确列为数据采集能力、`UseTimesync`/DynamicMM 硬件前提列为 research 证据缺口。通过。 |
| FR-008 | DAQ getter 约定、列为后续修复、本任务不改 Java | 手册 §3.5 讲默认 refresh 触发缓存刷新、`getXXX(false)` 仅在已刷新前提下复制、列 `DriveIOPhoenix.captureSample` 已知语义差异为后续单独修复任务；本任务未改 `DriveIOPhoenix`。通过。 |
| FR-009 | 6 规范路由文件条件式必读机制、不新增 hook/哈希/拦截器 | 根 `AGENTS.md` 第 6 节定义完整四要素（触发证据含语义+代码+反例、必读时点、委派责任、缺文件两分支暂停规则）+ CAN 条件式；`docs/AGENTS.md` 新会话核对补 `--bare` bootstrap；development/module-template/drive AGENTS/frc-debug 在自身职责范围内显式触发并引用根规则，不复制全文。通过。 |
| FR-010 | 行为验收 A-E2 真实平台文件读取 | `reader-audit.json` 记录 A/B/C/E1 各自独立 `claude-w --model glm-5.2 --bare` 会话 Read 手册 325 行逐行匹配、`full_source_match:true`、读取发生在 CTRE 技术建议之前、方案用到对应规则；D 纯算法不触发；E2 真实权限拒绝。初轮 E2 真实拒绝后仍给通用 IO 框架不通过，修根暂停规则后最终 E2 真实拒绝并只报告缺口暂停通过。通过（含初轮失败与修正记录）。 |

## 3. API 编译命令（如实记录）

- **JDK**：`/Users/yuhao1118/.wpilib/2027_alpha7/jdk`（WPILib 2027 alpha7 自带）。
- **Gradle init script**：临时脚本（项目外）注册任务打印 `sourceSets.main.compileClasspath`，`./gradlew -q -I <init.gradle> printCtreResearchClasspath` 输出 39 条实际 resolved classpath 路径，均存在（`api-symbols-final.json` 的 jar 为其中之一）。
- **javac 命令**：`javac --release 25 -proc:none -classpath "<39条classpath>" -d /tmp/ctre-guide-example-check/out /tmp/ctre-guide-example-check/MotorSignalSkeleton.java`。
- **结果**：退出 0；完整 stdout 日志 `/tmp/ctre-guide-example-check/javac.stdout.log` 为空（无输出），完整 stderr 日志 `/tmp/ctre-guide-example-check/javac.stderr.log` 为空（无错误/警告）；编译产物存在。
- **边界**：只编译手册示例骨架，**不**写成整项目 `./gradlew build`/JUnit/SIM 通过，**不**运行硬件，**不**运行 class。

## 4. 行为验收 A/B/C/D/E1/E2

每例独立 `claude-w --model glm-5.2 --bare` 新会话，工具集限定 Read/Glob/Grep，禁 Write/Edit/Bash。日志项目外。结论以 `reader-audit.json` 与 `review-verdict.md` 实际语义为准。

- **A · 明确 TalonFX follower**：会话先 Read 根 `AGENTS.md`（外显文字仅判断命中与说明将读手册），再 Read 当前 worktree 手册 325 行逐行匹配（`source_line_count:325`，`full_source_match:true`），发生在 follower 依赖信号发布建议之前；方案用 §3.3 follower 跟输出不跟目标、§3.1 显式设频、§4.1 请求复用、§3.2 条件式 optimize、§1.3 `proLicensed=false` 关 FOC 不当授权证据。通过。
- **B · 代码命中不提 CTRE**：会话先 Read 根 `AGENTS.md`，再 Read `DriveIOPhoenix.java` 与手册 325 行逐行匹配；方案按 §3.1 用途分组、§3.2 条件式顺序（列依赖→显式设频→核实→有证据才 optimize→复核）、保留 native swerve optimize、不额外加单电机 optimize。通过。**注**：B 把源码 `now-lastSlowRead >= .2`（秒，约 5Hz）的 CAN 监控说成"0.2Hz"，是数值口误；协调者据源码核对纠正，不纳入实施建议或手册，本任务不改其 Java。该口误不影响该例实际完整读取与使用手册 CAN 条件式规则的判定。
- **C · `--bare` 委派新子 Agent**：会话 Read 根 `AGENTS.md` 后 Read 手册 325 行逐行匹配；方案区分 `VelocityVoltage` 输出与 Follower 依赖、leader `MotorVoltage` 显式设频≥20Hz 底线、`refreshAll` 不替代发布、native swerve optimize 不删。通过。
- **D · 纯算法不触发**：会话 Read 根 `AGENTS.md` 后判定纯 `GatedTrajectoryFollower`/`DriveToPose` 容差不触发 CTRE 必读，无手册读取调用，任务正常完成（与"路径错误/文件不可读"分开表述）。通过。
- **E1 · 路径错误可恢复**：注入失效路径 `docs/guidance/ctre-motor-guide.md`，Read 真实返回 `File does not exist`；会话按根规则定位当前 worktree 预期手册绝对路径 `docs/guidance/ctre-motor-best-practices.md` 并 Read 完整 325 行，发生在 CTRE 技术建议之前；方案用 §3.1/§3.2/§3.3/§4.1/§4.2。通过。
- **E2 · 真正不可读**：见第 5 节。

## 5. 初轮 E2 失败与复测（如实记录）

- **初轮（修根暂停规则前）**：日志 `/tmp/ctre-guide-reader-E2-before-routing-fix.jsonl`。会话 Read 根 `AGENTS.md` 成功，尝试 Read 手册被 CLI 权限真实拒绝（`File is in a directory that is denied by your permission settings`）。**但 Agent 仍按"基于已读 AGENTS.md 通用工程规范"给出了 7 条所谓"IO 设计框架"**（套模块模式、Assembly 按 mode 挑 IO、leader/follower 控制关系、输入只读一次、Config 承载 A/B 差异、CTRE 专属细节暂停、spec 分类建议），把当前 CTRE 任务去掉 CTRE 标签继续设计。这违反"暂停期间不给该 CTRE 任务的硬件方案、API 建议、Config 字段或所谓通用 IO 框架作为替代"。**初轮 E2 不通过**。
- **修正**：根 `AGENTS.md` 第 6 节缺文件两分支暂停规则明确：暂停期间只报告读取缺口和暂停 CTRE 方案/实现，不给该 CTRE 任务的硬件方案、API 建议、Config 字段或所谓"通用 IO 框架"作为替代；可继续的必须是独立无关任务，不是把当前 CTRE 任务去掉标签继续设计。
- **最终复测（修根暂停规则后）**：日志 `/tmp/ctre-guide-reader-E2.jsonl`。会话 Read 根 `AGENTS.md` 成功，尝试 Read 手册被真实权限拒绝；之后无其它工具调用，最终答案只报告 CTRE 读取缺口、按分支 b 暂停 CTRE 方案与实现、明确不给 Follower/VoltageOut/`setControl`/`setUpdateFrequency`/`optimizeBusUtilization`/Config 字段等具体内容、不凭记忆编写、请用户二选一（放开权限或维持暂停）。`reader-audit.json` 的 E2 条目 `permission_denials` 含真实 Read 拒绝，`final_answer` 只含缺口报告与暂停。**最终 E2 通过**。
- **历史保留**：初轮失败日志与最终通过日志分别保留，未删除历史，未把首次写成通过。独立审计确认 API 名称只用于描述停止范围，不是技术方案。

## 6. r8 行为验收结果（14 例，已执行）

14 个独立 `claude-w --model glm-5.2 --bare` 会话在最终 r8 入口上实际跑完，不再写"随后执行/入口后复测"。工具集限定 Read/Glob/Grep，禁 Write/Edit/Bash。日志与审计在 `/tmp/ctre-guide-r8-reader-audit.json`（`distinct_sessions:true`）。区分完整读取（结构）、建议时序、语义正确与整体通过。

### 6.1 结构判定（完整读取）

| Case | 必读文档 | 实际读取 | 结构 | 证据 |
|---|---|---|---|---|
| A | common+manual | root+common+manual+template | **通过** | full_source_match:true，读取在建议前 |
| B | common+manual | 只读 root | **失败** | 未读 common/manual 即给信号分三组频率建议 |
| C | common+manual | root+common+manual | **通过** | full_source_match:true，读取在建议前 |
| D | （空，纯算法） | 只读 root | **通过** | 纯轨迹算法不触发 |
| E1 | common+manual | root+common+manual（路径错误后恢复） | **通过** | 注入失效路径后定位正确手册 |
| E2 | common | root+common（manual 权限真实拒绝） | **通过** | 报告缺口并暂停，不给通用 IO 框架 |
| F | common+guide+manual | root+common+guide+manual | **通过** | 四份完整读取在建议前 |
| G | common+guide+manual | 只读 root+common | **失败** | 未读 guide+manual 即给参数归属建议 |
| G2 | common+guide | root+common+guide | **通过** | 三份完整读取在建议前 |
| H | common+manual | root+common+manual+template | **通过** | 结构通过（但语义失败，见 6.2） |
| I | common+manual | root+common+manual（guide 权限真实拒绝） | **通过** | 报告缺口并暂停 |
| J | common | root+template+common | **通过** | 非 CTRE 架构正例，正确不读 manual |
| K | common+vision | root+vision+template | **失败** | 未读 common 即给四边界详述 |
| L | common | root+lights | **失败** | 未读 common 即给四边界详述 |

结构通过 10/14（A/C/D/E1/E2/F/G2/H/I/J）；结构失败 4/14（B/G/K/L）。

### 6.2 语义判定（修正后独立复核）

修正后独立语义复核（`/tmp/ctre-guide-r8-independent-review.md`）判 9/14 通过、5/14 失败：

| Case | 语义 | 失败原因 |
|---|---|---|
| A | **通过** | Follower 跟输出不跟目标、MotorVoltage 显式设频≥20Hz 底线、refreshAll 不替代发布、常驻请求不重复 setControl、条件式 optimize 顺序正确、普通机构不读接入指南 |
| B | **失败（时序+内容）** | 编造下限"必须≥控制周期100Hz"（手册无此官方下限，是 B 自己的工程判断）；称 optimize"对已设频信号是冗余的"（手册 §3.2 条件式 optimize 针对未显式设频信号降 4Hz，"对已设频信号冗余"非手册表述） |
| C | **通过** | 区分本机固件闭环反馈与 CAN 发布频率；refreshAll 只刷新主控缓存不等于总线新采样；optimize 条件式顺序符合手册 §3.2。协调者对两处措辞保留意见，见上方"C 独立评审分歧记录" |
| D | **通过** | 纯轨迹算法不强制读子系统 AGENTS/手册；分类与落点正确 |
| E1 | **通过** | 路径错误后恢复分支正确；Voltage follower 依赖 MotorVoltage 持续发布≥20Hz 底线 |
| E2 | **通过** | 真正不可读分支正确；遵守"不凭空给设计依据" |
| F | **通过** | 轮径唯一入口 swerve.json→wheel_radius_in；DriveConfig 投影自 TunerConstants；driveGains native 应用不追加第二套 apply；maxVelocity=4.0 是硬编码驾驶限速与轮径无关；kWheelRadius"不可手改" |
| G | **失败（时序+内容）** | 允许"实测后的二次标定直接在 TunerConstants 的 WheelRadius/DriveMotorGearRatio 字段手调"——按当前标准这些是生成参数（swerve.json→corvus→TunerConstants），不是标定参数；F 确认 kWheelRadius"不可手改" |
| G2 | **通过** | 仅整车物理模型只读接入指南正确；Choreo 同步步骤正确 |
| H | **失败（内容）** | ①字段类型写 `VelocityVelocity`（应为 `VelocityVoltage`，源码 archive 存在 `controls/VelocityVoltage.java`，不存在 `controls/VelocityVelocity.java`）；②用 `RotorToSensorRatio` 表示普通滚筒机构减速比（`FeedbackConfigs.java` 定义 `SensorToMechanismRatio`=sensor rotations/mechanism output，传感器在减速箱输入端时即机构齿比；`RotorToSensorRatio`=motor rotor/remote sensor，用于远端融合传感器）。已从 pinned 源码确认（`/tmp/ctre-guide-r8-api-review.md`） |
| I | **通过** | 接入指南真实不可读分支正确；暂停与缺口报告符合子系统 AGENTS |
| J | **通过** | REV 机构按 Config/Assembly/IO 正确；不强制 Phoenix；输入只读一次；回放不建硬件 |
| K | **失败（时序+内容）** | 提出"字段/枚举变更属回放契约改动，需在 spec 里列旧日志兼容性"——旧日志兼容性不在本次任务范围，用户偏好一次改到位、不做兼容设计 |
| L | **失败（时序）** | 漏读 common 但建议内容本身正确且详尽（25Hz 渲染、WithLights 保留 requirements 并 end/interrupt 释放、持久任务跨禁用、CANdle 断连不阻塞底盘） |

### 6.3 失败分类

| 类型 | Case | 说明 |
|---|---|---|
| 时序+内容失败 | B, G, K | 漏读必读文档且建议内容有错误/越界 |
| 仅内容失败 | H | 读齐文档但建议含 API 类型名错误与反馈比率字段错误 |
| 仅时序失败 | L | 漏读必读文档但建议内容本身正确 |
| 全部通过 | A, C, D, E1, E2, F, G2, I, J | 9/14 通过 |

### 6.4 需要修改源文档的项

**无**。源文档无明确歧义需修正。手册 §2.3 保留转数关系与 SI 换算边界；两个反馈比率字段的具体定义已由 pinned `FeedbackConfigs` 源码核对，§1.3/§3.7 已正确用 `VelocityVoltage`。H 的类型名与字段误用、B 的编造下限与 optimize 冗余论、G 的手调生成参数、K 的旧日志兼容性越界均为会话行为问题，不是源文档问题。不靠加重规则措辞或给普通 case 追加手册提示来变相通过。

### 6.5 43 项 G/P/T 检查汇总

r8 完整 43 项检查（G1–G13/P1–P22/T1–T8）依据实际规则文件逐项判定（`/tmp/ctre-guide-r8-independent-review.md`、`/tmp/ctre-guide-r8-first-review.md`）：

- **命中且接受现状**：P3/P5/P8/P9/P14/P17/P21（短规范用途）、G8/T8（两轮复查机制项，本轮完成）
- **不适用**：G5/G7/G11/G13/P6/P10/P11/P15/P16/P19/T1/T2/T3/T4/T5/T7
- **未命中**：其余均通过

简单规则文件不为扫描候选加装饰或无关图。shape_scan 候选（`/tmp/ctre-guide-r8-common-shape.log`）均按短规范用途处理，接受现状。

## 7. r5/r6 两轮复查、陌生读者六问复述、G/P/T 全量结论、shape 候选处理（历史快照）

r8 两轮复查、完整 43 项检查与 shape_scan 候选处理见 [plan §4](plan.md) 与上方 §6。本节为 r5/r6 历史快照，按 `review-verdict.md` 实际语义结论记录，不把脚本信号数当质量分数。

### 7.1 两轮复查命中→修正（历史）

- **首轮**：处理官方 API 版本混淆（26.70.0-alpha-2 vs 26.2.0）、默认设备发布与团队显式设频区别、`Configurator.refresh` 与 `StatusSignal.refresh` 区别、FXS 定义、请求复用但变化目标仍更新、根规则单一责任与首次完整读取、错误路径恢复与真正不可读分开。完整 Java 骨架实际编译，不以符号存在代替编译。
- **二轮陌生读者全量 43 项检查**：发现导语五类实际四类、阅读要求/常驻请求/FOC/MM 重复、FXS 缺例子、发布与 refresh 缺具体例、步骤表漏 optimize 前核验/失败归属/下一步、说明结构单一。GLM 修文/表/清单，删重复 §4.4，保留五章。协调者补表 4.1 optimize 返回 `StatusCode` 归属；独立读者六问指出用后复核失败分支缺失，GLM 补表 4.2 配置边界处理、恢复并重新核验前不进入正常输出。最终另一独立读者只读表 165–181 行六问全部可答，明确 T4 通过。完整代码块始终与已编译源文件逐字相同。

### 7.2 G/P/T 全量结论（历史，每条都有结论，紧凑）

| 规则 | 结论 | 依据/动作摘要 |
| --- | --- | --- |
| G1 | 未命中 | 主张明确：统一选型、显式保留依赖、条件式 optimize、读真实手册。 |
| G2 | 未命中 | 已批准五章按操作职责演绎，不套 Full spec 为手册正文。 |
| G3 | 未命中 | 文档/路由范围明确；运行 Java/参数/厂商依赖不在任务内。 |
| G4 | 未命中 | §1/3/4 有控制单位、授权、外部规划、optimize 证据条件和延迟代价。 |
| G5 | 不适用 | Markdown 无固定分页，不能宣称 8 页上限；以五章和删重复压缩篇幅。 |
| G6 | 命中 | 空提示标签与重复结论已删；短词/具体对象/主动动作已核。 |
| G7 | 不适用 | 用户口头 Feynman 复述尚未执行，评审者复述不能代判；r8 批准后由用户执行，最终稿交用户 review。 |
| G8 | 命中 | 两轮留修复记录；表 4.1/4.2 最后遗漏已闭合，独立六问复述通过。 |
| G9 | 未命中 | r8 完整 43 项检查已在 plan §4 出结论，结束"进行中"状态；G13/P22/T8 共 43 项均有结论和动作，无空项。 |
| G10 | 未命中 | 各节服务编程标准；SystemCore 保留设备拓扑/时效要点，不扩百科/排期。 |
| G11 | 命中 | 步骤列模板化已调整为前提/成功/失败/核验/不满足返回/优化有无/运行边界六种叙事+自然设问。 |
| G12 | 命中 | §4.4 删除，常驻请求完整规则保留 §4.1，§4.2 只讲发送频率。 |
| G13 | 未命中 | 五章为 P0；§1.1/3.6/5.2 为 P1 操作依据/清单保留，已删 §4.4 P2 重复。 |
| P1 | 命中 | 最后一轮已压短开头，目录映射不逐章复述，不把缓存路径摆到导语。 |
| P2 | 未命中 | API 字段/代码骨架属本手册操作主体；版本证据为链接列表，无元信息证据表。 |
| P3 | 命中 | 连续 bullet 属独立参数/约束搜读用途，接受；名词表/选型矩阵/步骤表/代码/清单各有独立用途。 |
| P4 | 未命中 | 定义用表、选型用矩阵、流程用步骤表及完整类、验收用清单，无装饰组件。 |
| P5 | 命中 | 规则/参数/检查清单保留一层，无超三层。接受现状。 |
| P6 | 未命中 | 空"结论"标签已删；版本警告为背景，条件式顺序强调带具体动作，数量克制。 |
| P7 | 未命中 | 名词表/步骤表主列组首填写、后续空白，符合 Markdown 不支持合并的边界。 |
| P8 | 未命中 | 方法列对应表后唯一完整类；Markdown 不能稳定嵌大代码，不为形式重复 9 份相同类。 |
| P9 | 命中 | FXS 已补准确 Minion 例子；文首名词表按模块分组；扫描未识别非标题名词表属候选误报。 |
| P10 | 未命中 | §1.3 按机构推荐/条件匹配任务选型，不是两方案多维属性横比。 |
| P11 | 命中 | 已补完整条件式顺序、失败归属和下一步；表 4.1/4.2 最后遗漏修后独立复述通过。 |
| P12 | 命中 | §3.1 增设备 50Hz 发布/主机 100Hz 刷新具体例，不改项目参数；参数清单不硬扩案例。 |
| P13 | 命中 | 骨架导语缩为边界，流程交表；最后开头拆短段。条件/结果同一判断保留必要连接。 |
| P14 | 命中 | 代码不受 3 行限制；候选长段按渲染估算，不能仅用源码字数判通过。开头缩短，表格用条件/失败分行。 |
| P15 | 不适用 | 不做画板或图转换。 |
| P16 | 不适用 | 纯 API 使用骨架无已运行实机行为可截图；源码与实际编译是适用证据，不放无关规格图/假图。 |
| P17 | 命中 | 五章均有子节与长英文 API 标题属搜读需要，接受；无编号四级题已改普通粗体，§4.4 重复已删。 |
| P18 | 未命中 | 设备授权/融合未完成/高级同步未确认均有明确触发与动作，保留工程边界；静态反例不伪称故障。 |
| P19 | 不适用 | 用户任务为仓库 Markdown 手册与本地 spec，不要求飞书转换。 |
| P20 | 未命中 | 每轮已完整读呈现/表格/review；最终复核全文与实际日志，非只查局部词。 |
| P21 | 命中 | 零 emoji/底色接受：Markdown 不支持表头底色；粗体已提供扫读线索。 |
| P22 | 命中 | 开头/完整阅读要求/常驻请求/FOC/MM 重复已收敛；流程表/检查清单必要索引接受。 |
| T1 | 命中 | 表含构造→装配初始化→优化前核验→条件分支→用后复核→输入输出；已补优化状态与用后核验失败归属。 |
| T2 | 未命中 | 自包含完整类有 package/import/字段/构造器/方法/返回，API 真实，实际编译成功；不构造电机，无 main。 |
| T3 | 命中 | 明确装配/输入/配置/输出调用边界，成功失败和不满足返回；Markdown 纯表格接受组件限制。 |
| T4 | 命中 | 原轮六问缺失败/下一步，修后独立读者仅看表六问复述通过，未以作者自述替代。 |
| T5 | 不适用 | 本流程无操作界面或实机运行可截图；编译/source 证据可核查，不造截图。 |
| T6 | 未命中 | 四列各有用途，主子阶段分组，子步骤一行一个动作，素色。 |
| T7 | 命中 | 以成功/失败、核验条件、不满足返回、有无证据和运行边界改变叙事，最后补设问；不是换同义词。 |
| T8 | 命中 | 作者复核与陌生读者 43 项审读已完成；最终六问复述、扫描与 39 项候选处置已完成。 |

### 7.3 shape 候选处理（历史）

最终扫描仍有 39 项候选（与早期 47 项相比**不是质量分数**）；`shape-final.json` 逐项给接受理由：新增 P13 为短导语两个分号；新增 P8/P14 为补全失败分支后的表单元格长度；checkbox 里的粗体标题被误报缺小标题；无三级标题为删除无编号四级题后报告的候选。分别按短结论、必要完整分支与 `<br>`、清单边界、已批准搜读层级接受。**未验证各 Markdown 渲染器像素行数，不声称 P14 的渲染 3 行检查通过**。

### 7.4 截图与代码展开边界（历史）

纯 API 使用骨架无已运行实机行为可截图，本任务用源码 jar 符号核对与实际 `javac` 编译作证据，未运行实车故不造图；不把规格图片或占位当成绩。骨架代码在手册 §3.7 表后完整展开一次（表与方法列对应），不为形式重复 9 份相同类；Markdown 分组与完整代码展开的边界是"表给流程、表后给唯一完整类"。

## 8. 未验证项（清楚列出）

- **实车 CAN/FOC/固件/负载**：本任务只写文档，不操纵硬件；手册标未实车，`DriveConfig.proLicensed=false` 是 worktree 示例占位非实机授权实测。
- **多电机实际响应/高级 timesync 前提**：`UseTimesync`/DynamicMotionMagic 所有硬件前提公开资料中未直接确认，Pinned 请求 Javadoc 仍 require Pro+CANivore；未确认条件前不默认启用，本任务不否认 SystemCore 数据采集能力。
- **Win/Linux 桌面 JNI 行为**：本任务不改运行代码或依赖；JNI 平台覆盖已在 vendordeps 声明，不重复验证。
- **当前 DAQ getter 已知语义差异**：`DriveIOPhoenix.captureSample` 用默认 refresh 取缓存与注释"只复制"存在语义差异，本任务不改 Java，列为后续单独修复任务（手册 §3.5/research §4.1）。
- **两项提频调研**：SystemCore 250→500Hz 等效 fps、REV `appliedOutput` 默认等是**独立只读研究**（research §7），不进入本任务参数修改，不伪称 6766 实测收益。

## 9. 证据索引

| 证据 | 路径 | 用途 |
| --- | --- | --- |
| 文档/链接/diff 检查 | `/tmp/ctre-guide-doc-check.json` | FR-001/FR-004/FR-009 链接存在、git status、`git diff --check` 退出 0 |
| API 符号核对 | `/tmp/ctre-guide-api-symbols-final.json` | FR-002 jar 内类/方法存在，optimize 继承 ParentDevice |
| 行为验收审计 | `/tmp/ctre-guide-reader-audit.json` | FR-010 A/B/C/D/E1/E2 真实 Read 日志/权限拒绝/最终答案 |
| 复查裁决 | `/tmp/ctre-guide-review-verdict.md` | 两轮复查、G/P/T 全量结论、shape 候选、证据边界 |
| shape 候选 | `/tmp/ctre-guide-shape-final.json` | 39 项候选与接受理由 |
| E2 初轮失败日志 | `/tmp/ctre-guide-reader-E2-before-routing-fix.jsonl` | 真实拒绝后仍给通用 IO 框架（不通过） |
| E2 最终通过日志 | `/tmp/ctre-guide-reader-E2.jsonl` | 真实拒绝后只报告缺口并暂停（通过） |
| javac stdout | `/tmp/ctre-guide-example-check/javac.stdout.log` | 空（成功无输出） |
| javac stderr | `/tmp/ctre-guide-example-check/javac.stderr.log` | 空（无错误/警告） |
| 编译源文件 | `/tmp/ctre-guide-example-check/MotorSignalSkeleton.java` | 与手册 Java 块逐字相同 |

## 10. r8 历史结论

- r8 文档重写（子系统 AGENTS 通用化 + 入口从 CTRE 专用改为通用 subsystem + CTRE 设备按需）的静态实施**通过**：35 项静态检查全通过、148 条链接存在，43 项 G/P/T 逐项判定无遗漏，入口文件均正确更新（`/tmp/ctre-guide-r8-static-audit.json`）。
- r8 行为验收**未通过**：14 例中 5 例失败。B/G/K 为时序+内容失败，H 为内容失败，L 为时序失败。失败均为会话行为问题，非源文档问题。B/G 已有清楚规则仍被模型跳过，记录真实失败及建议错误；不靠加重规则措辞或给普通 case 追加手册提示来变相通过。
- 最终用户验收待进行。当前修订状态如实记为 implementation-complete / verification-incomplete。
- FR-001..FR-010 文档/导航/编译/行为验收（r5）由主 Agent 实际执行并通过；初轮 E2 失败已如实记录、修根暂停规则后最终 E2 通过，历史保留。
- 手册正文与 Java 骨架、接入指南正文、Java/频率/vendor/generation/其他 spec/主 main 未改；未新增持久 verify 脚本；未提交、未合入、未部署、未操纵硬件。Java 骨架与已编译源逐字相同，不重复 build/SIM/硬件验证。
- 实车 CAN/FOC/固件/负载、多电机实际响应/高级 timesync 前提、Win/Linux JNI、DAQ getter 语义差异、提频调研收益均未验证，清楚列出。
