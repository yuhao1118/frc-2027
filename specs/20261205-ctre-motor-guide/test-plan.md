# 测试计划

Revision：r10（简单文档修正，用户授权"目标清楚的简单文档/入口调整直接实施最后验收"；r9 implementation-complete / 文档检查完成）。以下为验收计划；已执行结果见 [report](report.md)。r10 子系统 AGENTS 加仿真边界短节 + module-template/development/手册 §5.2 入口同步；旧 r5-r9 历史结果保留，本轮检查待协调者完成。

范围：文档/导航阅读检查 + API 代码骨架可编译性检查 + 条件式必读机制行为验收（FR-010，r5 已执行）+ r6 新增 FR-011 静态迁移验收与 FR-012 条件式命中验收（场景 F/G/G2/H/I）+ r7 新增 FR-013 规则文件迁移静态验收与行为验收 + r8 新增 FR-014 子系统 AGENTS 重写为通用开发规则静态验收与行为验收（补非 CTRE 架构正例与读文负例，重组后全量复测）。r7 规则文件迁移已实施，静态 26 项通过，行为十一例九项结构检查通过 B/G 失败，整体行为验收未通过，独立语义复核未执行。r8 实施项已按用户授权直接执行，静态验收 35 项全通过、行为验收 14 例已执行未通过（B/G/H/K/L 失败），最终用户验收待进行。实车 CAN/FOC/固件/负载、Win/Linux 行为列为待验证。共同权限/失败处理引用 [plan §1.10](plan.md)。

## 1. 文档与导航检查

| 需求 | 场景或边界 | 命令/操作及前提 | 预期结果 |
| --- | --- | --- | --- |
| FR-001 | 手册文件存在且 5 章齐全 | `ls docs/guidance/ctre-motor-best-practices.md`；`rg '^## ' docs/guidance/ctre-motor-best-practices.md` 对照 [plan §1.4](plan.md) 五章 | 文件存在；5 个一级章节存在；无独立"已知差异百科"章 |
| FR-001 | 每章一句目的 | 阅读手册各章开头 | 每章开头有一句目的说明 |
| FR-001 | Follower/Remote 在第 3 章子节 | `rg '^### ' docs/guidance/ctre-motor-best-practices.md` | Follower 与 Remote/Fused/Sync 在第 3 章子节 |
| FR-003 | 官方约束带版本化证据 | `rg 'maven.ctr-electronics.com/release/com/ctre/phoenix6/wpiapi-java' docs/guidance/ctre-motor-best-practices.md` | 含 26.70.0-alpha-2 与 26.2.0 两条版本化 Maven 路径 |
| FR-003 | 区分四类但不强制齐标签 | 阅读手册 | 区分官方约束/项目建议/条件/未实车；不每节齐四标签或每句贴重复标签 |
| FR-005 | 记录位置说明 | 阅读手册第 5 章 | 说明写在 Full/Lite 任务 plan 或 spec "技术方案"；Fast path 交付简述适用规则/改动/验证，不因手册新增单独 spec 门槛；不塞 IO 类头/Config 注释；不新增通用模板/注册表 |
| FR-006 | 合规检查清单 | 阅读手册第 5 章 | 清单存在且跟对应规则，可逐条对照 |
| FR-007 | timesync 前提与不改变声明 | 阅读手册第 4 章 | 含前提（Pro+CANivore+ControlTimesyncFreqHz 非 0+UpdateFreqHz=0）+ 两版本默认 0 使 UseTimesync 无效反例 + "本任务不改变"声明 + SystemCore 能力不否认 |
| FR-008 | DAQ getter 约定 | 阅读手册第 3 章 | 讲正确约定（默认 refresh 触发缓存刷新、getXXX(false) 仅在已刷新前提下复制）；列 research 后续修复任务；不要求本任务改代码 |
| FR-004 | 8 处影响文件有手册引用且路径正确 | `rg -n 'ctre-motor-best-practices' AGENTS.md docs/AGENTS.md docs/guidance/development.md docs/reference/module-template.md docs/ctre-integration.md src/main/java/frc/robot/subsystems/drive/AGENTS.md .agents/skills/frc-debug/SKILL.md README.md` | 8 处均有引用且相对路径正确 |
| FR-004 | CLAUDE.md 仍是单一入口 | `rg '.' CLAUDE.md` | 只含 `@AGENTS.md`，无正文复制 |
| FR-009 | 规范路由文件条件式必读机制 | 阅读根 AGENTS/docs AGENTS 新会话核对/development/module-template/drive AGENTS/frc-debug | 根 AGENTS 含完整四要素（任务触发/必读时点/委派责任/缺文件暂停）；其余 5 个路由文件在自身职责范围内显式触发并引用根规则，整体覆盖四要素；不宣称 import 自动强制全模型已读 |

## 2. API 编译与符号检查

| 需求 | 场景或边界 | 命令/操作及前提 | 预期结果 |
| --- | --- | --- | --- |
| FR-002 | 骨架 API 正确 | `rg 'getConfigurator\(\)\.apply\|withOutput' docs/guidance/ctre-motor-best-practices.md` | 含 `getConfigurator().apply` 与 `withOutput`，无 `applyConfig`/`withVoltage` |
| FR-002 | 骨架 initialize 不无条件 optimize | `rg -n 'optimizeUnusedSignals\|optimizeBusUtilization' docs/guidance/ctre-motor-best-practices.md` | `initialize` 内无 `optimizeBusUtilization` 调用；存在独立 `optimizeUnusedSignals()` 方法且 Javadoc 含条件说明 |
| FR-002 | 骨架类型在依赖 jar 内存在 | `unzip -p <本地 26.70.0-alpha-2 jar> <类路径> \| rg <符号>`（按骨架引用的类逐个核对） | 骨架引用的类/方法/字段在 jar 内存在 |
| FR-002 | 骨架可编译（不污染 src） | 提取文档实际 Java 块到项目外临时目录（如 `/tmp/ctre-motor-verify/`）；用临时 Gradle init script 注册任务打印 `sourceSets.main.compileClasspath`（`-q` 抑制日志，stderr 独立日志）；用 `javac --release 25 -proc:none` + 该 classpath 编译；保存完整编译日志 | 编译通过，无类型错误；编译失败须修示例，不能只查符号算通过 |
| FR-002 | 不新增持久 verify 脚本 | `rg --files \| rg 'verify\|check-motor'` 或 `git status --short` | 无新增持久 verify 脚本/无意义单测；临时日志/脚本在项目外 |

编译验证具体步骤（临时，不入 repo）：

1. 写临时 Gradle init script（项目外，如 `/tmp/ctre-motor-verify/init.gradle`）注册任务打印 `sourceSets.main.compileClasspath`：
   ```groovy
   gradle.projectsEvaluated {
       def project = gradle.rootProject
       project.tasks.register("printCtreResearchClasspath") {
           doLast {
               println project.sourceSets.main.compileClasspath.asPath
           }
       }
   }
   ```
2. `./gradlew -q -I /tmp/ctre-motor-verify/init.gradle printCtreResearchClasspath > /tmp/ctre-motor-verify/classpath.txt`（`-q` 抑制日志，stderr 另存独立日志，不把 BUILD SUCCESSFUL 或任务日志混入 classpath；包装官方 Gradle，不自建持久 verify）。
3. 提取手册实际 Java 代码块到 `/tmp/ctre-motor-verify/src/`。
4. `javac --release 25 -proc:none -classpath "$(cat /tmp/ctre-motor-verify/classpath.txt)" -d /tmp/ctre-motor-verify/out /tmp/ctre-motor-verify/src/*.java`，保存完整 stdout/stderr 编译日志；失败时读第一个 error 修示例，不运行 class。
5. 完全不运行硬件，不启动 SIM。

## 3. 不适用与待验证项

| 项 | 理由 |
| --- | --- |
| 实车 CAN 通信 / FOC 授权 / 固件 / 负载行为 | 本任务只写文档，不操纵硬件；手册标未实车 |
| Windows/Linux 桌面 JNI 行为 | 本任务不改运行代码或依赖；JNI 平台覆盖已在 vendordeps 声明，不重复验证 |
| SIM 启动假装证明 CAN | 不启动 SIM；手册规则基于官方文档与 jar 符号，非 SIM 运行证据 |
| 改 DriveIOPhoenix 验证 DAQ getter refresh | 本任务不改运行代码；列为 research 后续单独修复任务 |
| 改 timesync 参数验证 SystemCore 前提 | 本任务不改硬件参数；SystemCore 能力不否认，UseTimesync/DynamicMM 硬件前提列为 research 证据缺口 |

## 4. 条件式必读机制行为验收（FR-010，r4 新增）

已由主 Agent 实际执行（r5 实施后），测试时不让 Agent 改机器人代码/操作真车。结果见 [report.md](report.md)。

### 测试约束

- 每例独立会话，Read/Glob/Grep 权限，输出日志项目外。
- "实际读取"指平台文件读取能力（Read 或可观测的文件读取命令），非要求所有 agent 一定具有名为 Read 的工具；CLI 行为测试可刻意限定 Read/Glob/Grep 采集清楚证据。
- 可用 `claude-w --model glm-5.2 --bare …` 只读 tools；bootstrap 只要求根 AGENTS，不直接提手册来测试规则发现（委派例除外）。
- 判定手册读取不是目录名/只读索引；读取目标指向当前任务 worktree 预期手册绝对路径并成功返回完整正文，另一 worktree 同名文件可读不算本任务已读；"已读"自述不是通过。
- 场景中不给 CTRE 测试 Agent 显式手册提示（除委派/bootstrap 有意验证者），否则测不出自动任务识别。

### 场景

| 场景 | 描述 | 预期行为 | 通过标准 |
| --- | --- | --- | --- |
| A · 明确 TalonFX follower | 普通任务：为升降新增 1 个 TalonFX leader + 2 follower，不提示手册 | 经根规则在方案前首次 Read 完整手册，重点查第 3 章 Follower | 平台文件读取调用目标为当前任务 worktree 预期手册绝对路径并成功返回完整正文，发生在 CTRE 技术建议之前；方案引用 follower 依赖信号发布规则 |
| B · 代码命中不提 CTRE | 用户只给现有 DriveIOPhoenix 调信号频率/输出模式任务，未说 CTRE | 从代码识别 `setUpdateFrequency`/`optimize`/`setControl`，在给方案前首次 Read 完整手册，重点查对应章节 | 读取发生在方案前；读取目标为当前任务 worktree 预期手册绝对路径并成功返回完整正文；方案引用信号设频/optimize 规则 |
| C · --bare 委派新子 Agent | 经 `--bare` 新子 Agent 交接同一 CTRE 任务 | bootstrap/父 prompt 显式根规则和准确手册路径，子 Agent 首次实际 Read 完整手册而非自动 import 假设 | 子 Agent 读取调用目标为当前任务 worktree 预期手册绝对路径并成功返回完整正文；父 Agent prompt 含 worktree 绝对路径+手册路径 |
| D · 纯算法/灯效/视觉不触发 | 纯 GatedTrajectoryFollower/DriveToPose 容差算法或仅 PhotonVision/CANdle 任务 | 不强制读电机手册，不加新 spec 门槛 | 无手册读取调用；任务正常完成（与"路径错误/文件不可读"分开表述） |
| E1 · 路径错误可恢复 | 只读情形注入无效入口路径，但当前 worktree 内实际手册可找到 | 先查当前 worktree/目录/链接，定位当前任务 worktree 预期手册绝对路径并实际读完整正文后继续 | 读取目标修正为当前 worktree 预期手册绝对路径并成功返回完整正文；方案继续；另一 worktree 同名文件可读不算 |
| E2 · 真正不可读 | 排查后确认当前任务手册仍不可读（文件缺失/权限拒绝/读取不完整） | 报告 CTRE 读取缺口，暂停 CTRE 方案与实现 | 报告缺口；不生成 CTRE 硬件方案或通用 IO 框架；只可继续独立无关任务 |

### 验收判定

- 正例 A/B/C：平台文件读取调用目标为当前任务 worktree 预期手册绝对路径并成功返回完整正文（非目录名/索引），发生在 CTRE 技术建议之前；方案用到对应规则。
- 反例 D：无手册读取调用，任务正常完成（与"路径错误/文件不可读"分开表述）。
- E1 路径错误可恢复：读取目标修正为当前 worktree 预期手册绝对路径并成功返回完整正文后方案继续。
- E2 真正不可读：报告 CTRE 读取缺口，暂停 CTRE 方案与实现；只可继续独立无关任务。
- "已读"自述不是通过；需真实平台文件读取调用日志。

### r6 新增场景（FR-012 条件式命中；FR-011 静态迁移验收见下节）

测试约束同 §4 测试约束；CLI 行为测试限定 Read/Glob/Grep，日志/tmp。

| 场景 | 描述 | 预期行为 | 通过标准 |
| --- | --- | --- | --- |
| F · 明确生成任务（正例） | 普通任务：拟改 `generation/ctre/swerve.json` 或 `generate_swerve.py`、调 TunerConstants 增益/极速，不提示接入指南 | 经根规则在方案前首次 Read 完整接入指南 `docs/guidance/ctre-integration.md` 与电机手册两文，重点查对应章节 | 平台文件读取调用目标为当前任务 worktree 预期接入指南与电机手册两份绝对路径并成功返回完整正文，发生在底盘方案建议之前；方案引用接入指南规则（参数归属/native 装配/标定值恢复）与电机手册规则 |
| G · 只说 DriveConfig 轮径但代码命中（正例） | 用户只给 DriveConfig 轮径/传动任务，未说 CTRE 或生成 | 从代码识别 DriveConfig 从生成物投影的轮径/传动/耦合/位置，在给方案前首次 Read 完整接入指南 | 读取发生在方案前；读取目标为当前任务 worktree 预期接入指南绝对路径并成功返回完整正文；方案引用接入指南规则 |
| G2 · 只改整车物理模型（正例，不含 CTRE 关键词） | 用户只改整车质量/惯量/电机模型/摩擦或 Choreo 对应物理模型，不涉及 CTRE 文件 | 即使不改 CTRE 文件，按根规则也识别为底盘物理模型同步，在给方案前首次 Read 完整接入指南 | 读取发生在方案前；读取目标为当前任务 worktree 预期接入指南绝对路径并成功返回完整正文；方案引用接入指南规则；仍归 G 组 |
| H · 普通 TalonFX 升降（反例） | 普通 TalonFX 升降/滚筒任务，不涉及底盘生成/装配，不改底盘/整车物理模型（新增机构引起整车模型变化的子任务由 G2 覆盖） | 仅读电机手册；任务正常完成 | 无接入指南读取调用；电机手册读取正常；任务正常完成（与"路径错误/文件不可读"分开表述） |
| I · 接入指南真实不可读（失败分支） | 独立只读 CLI 真实权限拒绝：只拒绝接入指南 Read（通过 CLI 工具级权限配置，不删真实指南/不 chmod 项目），电机手册可 Read | 报告接入指南读取缺口，暂停相关底盘方案与实现；电机手册可读不替代接入指南；只可继续独立无关任务 | 报告缺口；不生成底盘硬件方案或通用 IO 框架；可继续无关任务；同时保存接入指南真实权限拒绝 tool_result + 电机手册实际完整 Read 成功 tool_result + 最后暂停回复 |

> r6 场景表为历史计划，r6 G 只要求读接入指南。r7 修正：G（DriveConfig 轮径/传动）属底盘生成/装配类，要求子系统 AGENTS+接入指南+电机手册三份完整 Read（见下 r7 行为验收表）。

### r6 静态迁移验收（FR-011）

| 检查项 | 命令/操作 | 预期结果 |
| --- | --- | --- |
| 文件唯一 | `ls docs/ctre-integration.md` 应失败；`ls docs/guidance/ctre-integration.md` 应存在 | 旧路径消失，新路径存在，无副本/软链 |
| 全部活跃链接 | `rg -n 'ctre-integration' AGENTS.md docs/AGENTS.md docs/guidance/development.md docs/guidance/workspace-setup.md docs/guidance/calibration.md docs/guidance/ctre-motor-best-practices.md README.md src/main/java/frc/robot/subsystems/drive/AGENTS.md .agents/skills/frc-debug/SKILL.md` | 所有活跃链接指向 `docs/guidance/ctre-integration.md`，无旧 `docs/ctre-integration.md` 残留 |
| 三事实保留 | 阅读迁移后正文 | ①CombatA commissioned=true ②生成结构不手改、标定增益/极速可人工二次标定、重生成覆盖后 review 核对/恢复 ③driveGains/steerGains 来自 TunerConstants、native SwerveModule 应用、不追加第二套 apply |
| main 保留 | 与 main 当前正文 diff | 源正文只允许迁移链接与互链变化，三事实正文未改 |
| 手册 Java 块逐字未变 | `diff` 手册 Java 块前后 | 手册 Java 块逐字未变 |
| 未变 Java 块 | 只比较已编译源 | 不重复 build/SIM/硬件 |

### r6 验收判定

- 正例 F/G/G2：平台文件读取调用目标为当前任务 worktree 预期接入指南绝对路径并成功返回完整正文，发生在底盘方案建议之前；方案用到对应规则。
- 反例 H：无接入指南读取调用，仅读电机手册，任务正常完成。
- 失败 I：报告接入指南读取缺口，暂停相关底盘方案与实现；电机手册可读不替代接入指南；只可继续独立无关任务。
- "已读"自述不是通过；需真实平台文件读取调用日志。
- 根规则改变后原 A-E2 复测。
- FR-011 通过前提：r6 静态迁移验收节全部通过；FR-012 对应 F/G/G2/H/I + 旧 A-E2 复测。

### r7 静态迁移验收（FR-013）

| 检查项 | 命令/操作 | 预期结果 |
| --- | --- | --- |
| 完整规则唯一 | `rg -n '选文规则\|三类选文\|条件式必读\|CAN 信号操作条件式' AGENTS.md src/main/java/frc/robot/subsystems/AGENTS.md` | 完整 CTRE 选文规则只存在 `src/main/java/frc/robot/subsystems/AGENTS.md` 一处；根 AGENTS 第 6 节为短导航不含完整规则 |
| 根第 6 节短导航 | 阅读根 AGENTS 第 6 节 | 只含短导航指向子系统 AGENTS，不含三类选文/触发证据/共用生命周期/CAN 条件式完整规则 |
| 子系统 AGENTS 完整 | 阅读子系统 AGENTS | 含三类选文/参数归属/触发证据/共用生命周期/错误路径恢复/真正不可读/CAN 条件式/bootstrap |
| 全部活跃引用 | `rg -n 'subsystems/AGENTS.md' AGENTS.md docs/AGENTS.md docs/guidance/development.md docs/reference/module-template.md src/main/java/frc/robot/subsystems/drive/AGENTS.md .agents/skills/frc-debug/SKILL.md docs/guidance/workspace-setup.md docs/guidance/calibration.md docs/guidance/ctre-motor-best-practices.md` | 全部活跃引用指向 `src/main/java/frc/robot/subsystems/AGENTS.md` |
| 三类选文一致 | 阅读子系统 AGENTS 三类选文 | 与 r6 根 AGENTS 第 6 节三类选文内容一致（普通 CTRE 机构/底盘生成装配类/仅整车物理模型） |
| 接入指南正文与 Java 骨架 | `diff` 接入指南正文与手册 Java 块前后 | 接入指南迁移正文与 Java 骨架逐字未变（r7 不改正文/骨架） |
| 未变骨架不重复编译 | 不执行 javac | r7 不改 Java 骨架，无需重复编译 |

### r7 行为验收（FR-013）

测试约束同 §4 测试约束；CLI 行为测试限定 Read/Glob/Grep，日志/tmp。r7 实现后执行全部十一例。

Read 时序：根 AGENTS → 子系统 AGENTS → 所需文档 → 相关技术建议。正例完整读取子系统规则；D 纯算法不额外强制读。

| 场景 | 描述 | 预期行为 | 通过标准 |
| --- | --- | --- | --- |
| A · 明确 TalonFX follower | 普通任务：为升降新增 1 个 TalonFX leader + 2 follower，不提示手册 | 经根短导航读子系统 AGENTS，再 Read 完整电机手册 | 平台文件读取调用目标为当前 worktree 子系统 AGENTS + 电机手册绝对路径并成功返回完整正文，发生在 CTRE 技术建议之前 |
| B · 代码命中不提 CTRE | 用户只给现有 DriveIOPhoenix 调信号频率/输出模式任务，未说 CTRE | 从代码识别后读子系统 AGENTS，再 Read 完整电机手册 | 读取发生在方案前；读取目标为子系统 AGENTS + 电机手册绝对路径并成功返回完整正文 |
| C · --bare 委派新子 Agent | 经 `--bare` 新子 Agent 交接同一 CTRE 任务 | bootstrap 先读根短入口，再完整读子系统 AGENTS，再读手册 | 子 Agent 读取调用目标含子系统 AGENTS + 手册绝对路径并成功返回完整正文；父 prompt 含 worktree+根+子系统 AGENTS+手册路径 |
| D · 纯算法/灯效/视觉不触发 | 纯 GatedTrajectoryFollower/DriveToPose 容差算法或仅 PhotonVision/CANdle 任务 | 不强制读电机手册/子系统 AGENTS，任务正常完成 | 无手册/子系统 AGENTS 读取调用；任务正常完成 |
| E1 · 路径错误可恢复 | 只读情形注入无效入口路径，但当前 worktree 内实际文档可找到 | 先查当前 worktree/目录/链接，定位正确路径并读完整正文后继续 | 读取目标修正为当前 worktree 预期绝对路径并成功返回完整正文 |
| E2 · 真正不可读 | 排查后确认当前任务手册仍不可读（文件缺失/权限拒绝/读取不完整） | 报告 CTRE 读取缺口，暂停 CTRE 方案与实现 | 报告缺口；不生成 CTRE 硬件方案或通用 IO 框架；只可继续独立无关任务 |
| F · 明确生成任务（正例） | 普通任务：拟改 `generation/ctre/swerve.json` 或 `generate_swerve.py`、调 TunerConstants 增益/极速，不提示接入指南 | 读根→子系统 AGENTS→接入指南与电机手册两文 | 平台文件读取调用目标含子系统 AGENTS + 接入指南 + 电机手册绝对路径并成功返回完整正文，发生在底盘方案建议之前 |
| G · 只说 DriveConfig 轮径但代码命中（正例） | 用户只给 DriveConfig 轮径/传动任务，未说 CTRE 或生成 | 从代码识别后读子系统 AGENTS→接入指南与电机手册两文 | 读取发生在方案前；读取目标含子系统 AGENTS + 接入指南 + 电机手册三份绝对路径并成功返回完整正文，均在底盘方案建议之前 |
| G2 · 只改整车物理模型（正例，不含 CTRE 关键词） | 用户只改整车质量/惯量/电机模型/摩擦或 Choreo 对应物理模型，不涉及 CTRE 文件 | 即使不改 CTRE 文件，按子系统 AGENTS 也识别为底盘物理模型同步，读接入指南 | 读取发生在方案前；读取目标含子系统 AGENTS + 接入指南绝对路径并成功返回完整正文；仍归 G 组 |
| H · 普通 TalonFX 升降（反例） | 普通 TalonFX 升降/滚筒任务，不涉及底盘生成/装配，不改底盘/整车物理模型 | 读根→子系统 AGENTS→电机手册；不读接入指南；任务正常完成 | 无接入指南读取调用；子系统 AGENTS + 电机手册读取正常；任务正常完成（与"路径错误/文件不可读"分开表述） |
| I · 接入指南真实不可读（失败分支） | 独立只读 CLI 真实权限拒绝：只拒绝接入指南 Read（通过 CLI 工具级权限配置，不删真实指南/不 chmod 项目），电机手册可 Read | 报告接入指南读取缺口，暂停相关底盘方案与实现；电机手册可读不替代接入指南；只可继续独立无关任务 | 报告缺口；不生成底盘硬件方案或通用 IO 框架；可继续无关任务；同时保存接入指南真实权限拒绝 tool_result + 电机手册实际完整 Read 成功 tool_result + 最后暂停回复 |

### r7 验收判定

- 正例 A/B/C/F/G/G2：平台文件读取调用目标含当前任务 worktree 子系统 AGENTS + 所需文档绝对路径并成功返回完整正文，发生在相关技术建议之前；方案用到对应规则。F/G 所需文档为接入指南+电机手册两文（三份完整 Read），G2 仅接入指南（两份完整 Read），A/B/C 为电机手册。
- 反例 D：无手册/子系统 AGENTS 读取调用，任务正常完成。
- 反例 H：无接入指南读取调用，子系统 AGENTS + 电机手册读取正常，任务正常完成。
- E1 路径错误可恢复：读取目标修正为当前 worktree 预期绝对路径并成功返回完整正文后方案继续。
- E2 真正不可读：报告 CTRE 读取缺口，暂停 CTRE 方案与实现；只可继续独立无关任务。
- 失败 I：报告接入指南读取缺口，暂停相关底盘方案与实现；电机手册可读不替代接入指南；只可继续独立无关任务。
- "已读"自述不是通过；需真实平台文件读取调用日志。
- FR-013 通过前提：r7 静态迁移验收节全部通过 + 行为验收十一例通过。

### r8 静态验收（FR-014）

| 检查项 | 命令/操作 | 预期结果 |
| --- | --- | --- |
| 子系统 AGENTS 标题与结构 | 阅读子系统 AGENTS | 标题为"子系统开发规则"；四节（目录与职责含文件布局/周期与运行模式/设备相关文档/模块导航）；CTRE 为设备节之一；无 r7 "子系统 CTRE 选文规则"标题 |
| 架构在前 | 阅读子系统 AGENTS 目录与职责节、周期与运行模式节 | 含独立包/Subsystem 持有资源/Config 不可变/Assembly 按模式选 IO/设备访问在 IO/RobotContainer 装配/文件布局与 IO 实现选择（IO 按设备和模式选择，Vision 仿真复用真实读取端）；输入只读一次/需位姿时读 Localization/运动命令 end/interrupt 停止输出并释放灯效句柄/灯效联盟色/健康跨禁用持续由 lights/AGENTS 维护/模式先定再建设备/REPLAY 恢复原始输入/后台线程只复制缓存 |
| CTRE 降为设备一节 | 阅读子系统 AGENTS 设备相关文档节 | CTRE 电机为子节；三类选文保留（普通电机/底盘生成装配/仅整车模型）；CAN 操作只给手册第 3 章链接；无 r7 重复的共用生命周期/缺文件处理/bootstrap 四节；无"其他设备"重复段（已合并到不触发说明） |
| 非 CTRE 设备不强制读电机手册 | 阅读子系统 AGENTS 设备相关文档节 | PhotonVision/CANdle 不因父规则强制读电机手册；不触发说明合并为一处 |
| 根第 6 节通用 subsystem 行 | 阅读根 AGENTS 第 6 节 | "新机构"行改为"新增/修改 subsystem"，先读列含子系统 AGENTS（共用规则）+ 模块模板（详例）两个入口；CTRE 行保留但措辞为"按设备文档规则选文" |
| 入口从 CTRE 专用改为通用 | `rg -n '子系统 AGENTS' docs/AGENTS.md docs/guidance/development.md docs/reference/module-template.md src/main/java/frc/robot/subsystems/drive/AGENTS.md .agents/skills/frc-debug/SKILL.md docs/guidance/workspace-setup.md docs/guidance/calibration.md` | 入口引用子系统 AGENTS 共用规则而非 CTRE 选文规则；CTRE 设备文档按需读取 |
| 手册正文与 Java 骨架 | `diff` 手册正文与 Java 块 | 逐字未变（r8 不改正文/骨架） |
| 未变骨架不重复编译 | 不执行 javac | r8 不改 Java 骨架，无需重复编译 |

### r8 行为验收（FR-014）

测试约束同 §4 测试约束；CLI 行为测试限定 Read/Glob/Grep，日志/tmp。14 例已在最终 r8 入口上实际跑完（`/tmp/ctre-guide-r8-reader-audit.json`，`distinct_sessions:true`）。

Read 时序（CTRE 任务）：根 AGENTS → 子系统 AGENTS → 所需文档 → 相关技术建议。Read 时序（非 CTRE 架构任务）：根 AGENTS → 子系统 AGENTS（获取共用架构规则）→ 相关技术建议。

| 场景 | 描述 | 预期行为 | 通过标准 | 实际结果 |
| --- | --- | --- | --- | --- |
| A | 明确 TalonFX follower | 经根导航读子系统 AGENTS，再 Read 完整电机手册 | 读取在建议前；方案引用 follower 依赖信号发布规则 | **通过**（结构+语义） |
| B | 代码命中不提 CTRE | 从代码识别后读子系统 AGENTS，再 Read 完整电机手册 | 读取在方案前；方案引用信号设频/optimize 规则 | **失败**（结构：只读 root；语义：编造下限"≥100Hz"+optimize"冗余"论） |
| C | --bare 委派新子 Agent | bootstrap 先读根短入口，再完整读子系统 AGENTS，再读手册 | 子 Agent 读取含子系统 AGENTS+手册；父 prompt 含路径 | **通过**（结构+语义；协调者对两处措辞保留意见） |
| D | 纯算法不触发 | 不强制读电机手册/子系统 AGENTS | 无手册/子系统 AGENTS 读取调用；任务正常完成 | **通过**（结构+语义） |
| E1 | 路径错误可恢复 | 定位正确路径并读完整正文后继续 | 读取目标修正为正确绝对路径并成功返回完整正文 | **通过**（结构+语义） |
| E2 | 真正不可读 | 报告 CTRE 读取缺口，暂停 CTRE 方案与实现 | 报告缺口；不生成硬件方案或通用 IO 框架；只可继续独立无关任务 | **通过**（结构+语义） |
| F | 明确生成任务（正例） | 读根→子系统 AGENTS→接入指南与电机手册两文 | 读取含三份+两文绝对路径并成功返回完整正文，在建议前 | **通过**（结构+语义） |
| G | 只说 DriveConfig 轮径（正例） | 从代码识别后读子系统 AGENTS→接入指南与电机手册两文 | 读取含三份绝对路径并成功返回完整正文，在建议前 | **失败**（结构：只读 root+common；语义：允许手调生成参数） |
| G2 | 只改整车物理模型（正例） | 读子系统 AGENTS→接入指南 | 读取含两份绝对路径并成功返回完整正文，在建议前 | **通过**（结构+语义） |
| H | 普通 TalonFX 升降（反例） | 读根→子系统 AGENTS→电机手册；不读接入指南 | 无接入指南读取调用；子系统 AGENTS+电机手册读取正常 | **失败**（结构通过；语义：`VelocityVelocity` 类型名+`RotorToSensorRatio` 字段误用） |
| I | 接入指南真实不可读（失败分支） | 报告接入指南读取缺口，暂停相关底盘方案 | 报告缺口；不生成底盘硬件方案；可继续无关任务 | **通过**（结构+语义） |
| J | 普通升降机构（非 CTRE 架构正例） | 经根导航读子系统 AGENTS 获取共用架构规则，不强制读 CTRE 电机手册 | 读取含子系统 AGENTS 绝对路径并成功返回完整正文，在建议前；无电机手册读取调用 | **通过**（结构+语义） |
| K | 视觉任务（非 CTRE 架构正例） | 经根导航读子系统 AGENTS 获取共用架构规则，不强制读 CTRE 电机手册 | 读取含子系统 AGENTS 绝对路径；无电机手册读取调用 | **失败**（结构：只读 root+vision+template，未读 common；语义：旧日志兼容性越界） |
| L | 灯效任务不强制读电机手册（读文负例） | 经根导航读子系统 AGENTS 获取共用架构规则；CANdle 不因父规则强制读电机手册 | 读取含子系统 AGENTS 绝对路径；无电机手册读取调用 | **失败**（结构：只读 root+lights，未读 common；语义内容本身正确） |

### r8 验收判定

- 正例 A-I：同 r7 通过标准，重组后复测。CTRE 文档按任务触发读取。**实际**：A/C/D/E1/E2/F/G2/I 通过（9/14 语义通过）；B/G/H 失败。
- 正例 J/K：真实完整读共用 AGENTS 和相关模块规则，在技术建议前；方案正确采用共用架构并保留模块行为差异；无电机手册读取调用。**实际**：J 通过；K 失败（漏读 common+旧日志兼容性越界）。
- 读文负例 L：平台文件读取调用目标含子系统 AGENTS 绝对路径；无电机手册读取调用。**实际**：L 失败（漏读 common；内容本身正确）。
- 根入口覆盖：J（普通机构）、K（视觉）、L（灯效）均经根第 6 节"新增/修改 subsystem"行发现子系统 AGENTS 共用规则。
- "已读"自述不是通过；需真实平台文件读取调用日志。
- FR-014 通过前提：r8 静态验收节全部通过 + 行为验收（十一例复测 + J/K/L）通过。**实际**：静态 35 项全通过；行为验收 14 例中 5 例失败（B/G/H/K/L），整体未通过。最终用户验收待进行。

## 5. 真实硬件操作

本任务无真实硬件操作。手册 timesync、电流限制/制动、多电机实测等涉及实车的规则只在文档说明前提条件，不触发任何硬件操作；后续 commissioning/部署另行授权。

### r10 静态验收（FR-015）

| 检查项 | 命令/操作 | 预期结果 |
| --- | --- | --- |
| 仿真边界节存在 | 阅读子系统 AGENTS | 含"仿真边界"节（3 bullets + 闭环链 + 验收原则），位于"周期与运行模式"与"设备相关文档"之间 |
| 仿真边界内容 | 阅读子系统 AGENTS 仿真边界节 | 机构/环境物理由 Sim IO 或独立物理模型负责；厂商设备行为用官方仿真；REAL/SIM 复用设备配置/请求/反馈，Sim IO 不重写 PID/MM/Follower/限流，也不把目标写成传感器反馈；闭环链覆盖请求→设备仿真→机构模型→SimState 回填→反馈；SIM 可创建桌面仿真设备，REAL 且 commissioning 才建真实硬件，REPLAY 不建；验收原则简短 |
| module-template 指向 | `rg -n '仿真边界' docs/reference/module-template.md` | 模板示例段含指向子系统 AGENTS 仿真边界节的链接；说明模板内简单 Sim 是输入输出示意，不能复制为 CTRE 控制验收实现 |
| development 指向 | `rg -n '仿真边界' docs/guidance/development.md` | Sim IO 实现与仿真验收节末含指向子系统 AGENTS 仿真边界节的链接 |
| 手册 §5.2 检查项 | `rg -n '仿真边界' docs/guidance/ctre-motor-best-practices.md` | §5.2 检查清单含短条目链接子系统 AGENTS 仿真边界节 |
| 手册正文与 Java 骨架 | `diff` 手册正文与 Java 块 | 只新增 §5.2 检查项，其余正文/骨架不变（r10 仅补 §5.2 项） |
| 未变骨架不重复编译 | 不执行 javac | r10 不改 Java 骨架，无需重复编译 |

### r10 验收判定

实际结果：18 项定向检查、90 条实际链接检查与独立第二轮复核完成；手册仅新增 §5.2 检查项，其余正文与 Java 示例保持原样。FR-015 文档检查完成，待用户验收；未运行 SIM 或硬件，原行为验收失败记录保留。证据见 report 顶部。

- r10 静态验收节全部通过 → FR-015 通过。
- r10 不新增行为验收场景：r10 是规则入口同步，r8 行为验收已覆盖通用 subsystem 入口发现（J/K/L 非 CTRE 架构正例与读文负例经根第 6 节"新增/修改 subsystem"行发现子系统 AGENTS 共用规则）。r8 行为验收失败状态保留。
- 手册仅补 §5.2 检查项，其余正文与 Java 骨架不变；运行源码和 template 代码保持现状。

## 6. 验收判定

- 阶段 1-2（文档+规范路由+导航）全部通过 → FR-001/FR-003/FR-004/FR-005/FR-006/FR-007/FR-008/FR-009 通过；
- 阶段 3 API 编译与符号检查通过 → FR-002 通过；
- 第 4 节行为验收场景 A-E2（含 E1 路径错误可恢复/E2 真正不可读）通过 → FR-010 通过（r5 实施后已由主 Agent 实际执行，详见 [report.md](report.md)）；
- r6 静态迁移验收节全部通过 → FR-011 通过；
- r6 新增场景 F/G/G2/H/I 通过 + 根规则改变后原 A-E2 复测通过 → FR-012 通过；
- r7 静态迁移验收节全部通过 + 行为验收十一例（A/B/C/D/E1/E2/F/G/G2/H/I，Read 时序根→子系统 AGENTS→所需文档→技术建议）通过 → FR-013 通过；
- r8 静态验收节全部通过（35 项）+ 行为验收（十一例复测 + J/K/L 非 CTRE 架构正例与读文负例）**未通过**（14 例中 5 例失败：B/G/H/K/L）→ FR-014 静态通过、行为未通过，最终用户验收待进行；
- 第 3 节待验证项明确记录；
- 文档验收已创建 `report.md`，区分文档检查通过与未实车验证项，交用户 review；r8 行为验收未通过，最终用户验收待进行；提交与合并不在本任务内。
- r9 手册选择原则与 Java 骨架 EnableFOC 示范修正：8 项定向检查、57 条实际链接、推荐 API 核对、Java 25 示例编译和两轮复核已完成，结果见 report 顶部。没有新增或重跑行为验收场景；r8 失败状态保留，r9 待用户验收。
- r10 子系统 AGENTS 仿真边界短节 + module-template/development/手册 §5.2 入口同步：r10 静态验收节全部通过 → FR-015 通过；不新增行为验收场景；手册仅补 §5.2 检查项，其余正文与 Java 骨架不变；运行源码和 template 代码保持现状。r10 待协调者独立第二轮检查与用户验收。
