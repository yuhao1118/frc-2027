# CTRE 电机使用手册 Full Spec

Revision：r10（简单文档修正，用户授权"目标清楚的简单文档/入口调整直接实施最后验收"；r9 implementation-complete / 文档检查完成）。r9 完成手册选择原则与 Java 骨架 EnableFOC 示范修正；r10 子系统 AGENTS 加仿真边界短节 + 入口同步。上一版批准 r7（用户 2026-12-06"好的，执行吧"）。

r10 验证结果：18 项定向检查、90 条实际链接检查及协调者独立第二轮复核完成，待用户验收。手册仅新增 §5.2 检查项，其余正文、Java 示例与运行源码保持原样；没有执行控制链迁移、SIM 或硬件验收。实际记录见 report 顶部。

关联 spec：`specs/20261204-agent-tooling/`（r6 已批准）是扩展关系，沿其"AGENTS 读入口 → development 流程 → 模块 IO → run/observe/debug 验收"路径补一层 CTRE 电机编程标准，不另建开发或审批流程。与底盘生成参数接入指南互补：r5 时该文位于 `docs/ctre-integration.md`，r6 迁移到 `docs/guidance/ctre-integration.md`（FR-011/FR-012，r6 已实施）。r7 将根 AGENTS 第 6 节完整 CTRE 选文规则迁移到 `src/main/java/frc/robot/subsystems/AGENTS.md`，根第 6 节改为短导航（FR-013）。r8 据用户纠正重写子系统 AGENTS 为通用子系统开发规则——架构在前，CTRE 降为设备要求一节（FR-014）。r5/r6/r7 完成情况见 [report.md](report.md)。

r7 验收实测（历史）：静态 26 项通过（`/tmp/ctre-guide-r7-static-audit.json`）；行为十一例九项结构检查通过，B/G 失败；整体行为验收未通过，独立语义复核未执行（`/tmp/ctre-guide-r7-latest-reader-audit.json`）。

r8 验收实测：静态 35 项全通过、148 条链接存在（`/tmp/ctre-guide-r8-static-audit.json`）；14 例行为验收已执行，结构 10/14 通过（B/G/K/L 漏读），语义 9/14 通过（B/G/H/K/L 失败），整体行为验收未通过（`/tmp/ctre-guide-r8-reader-audit.json`、`/tmp/ctre-guide-r8-independent-review.md`）。最终用户验收待进行。详见 [report.md](report.md)。

r9 验证补记：GLM 5.2 完成正文修正，协调者完成 8 项定向检查、57 条实际链接检查、推荐 API 核对、Java 25 示例编译及独立第二轮复核。r9 文档检查完成，待用户验收；以下“待协调者验证”是实施时记录，当前结果以 report 顶部为准。r8 行为验收结果保持原样。

## 1. 背景与目标

### 1.1 需求来源

用户对比 AdvantageKit6766 参考项目后指出，操作 CTRE 电机 API 有两类易错优化：CAN 通信（跟随模式必须订阅某些信号才能生效）与控制模式选择（FOC / Motion Magic / 直接 Position/Velocity 等）。当前工程 `docs/reference/module-template.md` 只讲 Config/Assembly/IO 结构，`docs/ctre-integration.md` 只讲底盘生成参数接入，都没有 CTRE 电机设备配置、CAN 信号依赖、控制请求选择的统一标准。AI agent 写 CTRE IO 时容易漏订阅依赖信号、错配控制模式或误用 `UpdateFreqHz=0`。

### 1.2 目标

新增本工程 CTRE 电机编程标准 `docs/guidance/ctre-motor-best-practices.md`（下称"手册"），并建立可被 agent 实际执行的读取机制——agent 在命中 CTRE 电机任务时先识别、再从任务 worktree 根读取真实手册、按规则设计/留痕、委派或换上下文时重新保障、验收时核对真实 Read 而非自述。手册收敛到 5 个一级章节（见 [plan §1.4](plan.md)），每章一句目的，故障/反例跟对应规则。

### 1.3 范围

**r5 已实施（保留）**：手册正文 + 6 个规范路由文件 + 2 个人类索引已落地；FR-001..FR-010 文档/导航/编译/行为验收由主 Agent 实际执行，结果见 [report.md](report.md)。

**r6 新增**：

- **FR-011 迁移**：把 `docs/ctre-integration.md` 完整迁移到 `docs/guidance/ctre-integration.md`，保留四章（测量→生成→路线→验证/后续维护），不留旧路径兼容副本/软链。迁移源用实施时 main 当前正文；e57e574 仅标本轮调研快照。迁移保留三事实：①CombatA commissioned=true；②生成结构不手改，标定增益/极速可人工二次标定，重生成覆盖后 review 核对/恢复；③driveGains/steerGains 来自 TunerConstants，native SwerveModule 应用，不在 DriveIOPhoenix 追加第二套 apply。生成脚本一次生成 A/B 两份，重生成要核对两台车人工标定值（见 [research §8.2](research.md)）。本 worktree 旧正文三事实处过时，用 main 当前正文迁移。手册互链保留。
- **FR-012 条件式命中**：根 AGENTS 第 6 节定义唯一完整选择规则——一般 CTRE 运动电机任务读完整电机手册；拟改 `generation/ctre` 或 `generate_swerve.py`、generated `TunerConstants`（含增益/极速）、`DriveIOCombatA/B`/native 装配（含 DriveIOPhoenix 共享后端构造链/参数覆盖）/commissioning、`DriveConfig` 从生成物投影的轮径/传动/耦合/位置、底盘标定参数回写时，设计/建议前另完整 Read 当前 worktree 接入指南。参数归属：DriveConfig 轮径/传动/耦合/位置读取生成物；CombatA `maxModuleVelocity=5.12` 独立手填、B 才读 `SpeedAt12Volts`、`maxVelocity=4.0` 是独立驾驶限制，不把所有极速写成生成投影。修改轮组极速/其来源也读接入指南；普通驾驶手感/驾驶限速调参本身不因此强制读接入指南。即使不改 CTRE 文件，仅改整车质量/惯量/电机模型/摩擦或 Choreo 对应物理模型，也读接入指南。普通 TalonFX 升降只读电机手册，但新增机构若同步整车质量/惯量，该模型子任务读接入指南。按语义与受影响代码判断，用户没说 CTRE 也识别。反例：纯轨迹算法容差、PhotonVision、CANdle 灯效、仅改路线点而不改底盘模型不新增接入指南必读。读取失败处理见 [plan §1.10](plan.md) 缺文件规则。入口完整清单见 [plan §1.11](plan.md)。手册与接入指南职责分工：电机手册负责 Phoenix API/控制模式/信号/请求；接入指南负责 swerve 标准输入/生成物/参数归属/native 装配/标定值恢复。正文不互相复制。

**非目标**：修改现有 Java 代码、生成输入、vendordeps；创建新 skill、通用 Motor 基类、控制 DSL 或运行期校验器/注册表；设计项目自动兼容/兜底/运行期改模式逻辑；改变现有硬件、timesync 参数或总线拓扑；提交、合并、部署或操纵硬件；把四维选择表或合规清单塞入 IO 类头注释或 Config 注释；新增通用记录模板文件。

### 1.4 r7 规则文件迁移（用户意见 + 协调者认可）

用户指出 CTRE 设备操作都在 subsystem IO 里，完整规则放子系统 AGENTS 更合适，根 AGENTS 只留短导航。协调者认可：完整规则放 `src/main/java/frc/robot/subsystems/AGENTS.md`，根 AGENTS 只留短导航，保证生成参数、DriveConfig、Choreo 物理模型这些入口也找得到子系统规则。

r7 范围（规则文件迁移与入口同步，不改手册正文与 Java 骨架）：

- **FR-013 迁移**：新建 `src/main/java/frc/robot/subsystems/AGENTS.md`，作为全部子系统 IO 共享的 CTRE 选文规则入口。把当前根 AGENTS 第 6 节完整 CTRE 选文规则移入该文件，保留三类选文、首次完整读取、应用留痕、委派/新上下文、错误路径恢复/真正不可读和 CAN 条件式规则。普通电机与现有 native Swerve 区别按手册保持。
- 根 AGENTS 第 6 节只留短导航：涉及 CTRE 设备/底盘生成与装配/轮组参数与标定/整车物理模型同步，先读子系统 AGENTS，再按其中规则选文。完整规则由子系统文件维护。
- development、drive/AGENTS、module-template、frc-debug、workspace-setup、calibration、docs/AGENTS 目录与 bootstrap 说明，以及电机手册的规则链接，都引用子系统 AGENTS。各文件继续用职责内短说明。README 和接入指南保持导航用途。
- 父 Agent 委派时明确当前 worktree、根 AGENTS、子系统 AGENTS 及本任务必读文档的准确绝对路径与先读要求。`--bare` 先读根短入口，随后实际完整读子系统规则，再读所需文档。Choreo/PhysicsWorld/生成输入位于 subsystems 目录外，通过根短导航和对应 guidance 入口进入子系统规则。
- 首次读根→子系统 AGENTS→所需文档→相关技术建议的实际 Read 时序纳入行为验收。沿用 A/B/C/D/E1/E2/F/G/G2/H/I 十一例，在 r7 最终实现后执行；正例完整读取子系统规则，D 纯算法不额外强制读。I 保留"一文可读+另一文真实权限拒绝"；H 只读电机手册、G2 只读接入指南。
- 静态验收：完整规则只存在子系统 AGENTS 一处，根为短导航；全部活跃引用准确；三类选文一致；接入指南迁移正文与 Java 骨架继续保持。无需重复编译未变骨架。

### 1.5 r6 入口一致性修正（已批准规则，r6 已实施）

r6 真实验收发现：真实 F 会话读了两文，但被本 worktree 旧分支根 AGENTS 第 2 节"生成资产"行"生成文件禁止手改"与第 5 节"生成文件不手改"行误导，误认为生成后不能手调增益。r6 批准保留的三事实和主工作区当前规则已明确：官方生成结构不手改，TunerConstants 标定增益/极速允许人工二次标定，重生成后 review 恢复。此处是入口一致性修复，沿用主工作区已存在的同一规则，不改变 r6 已批准的方案/范围/验收。

修正范围（仅入口措辞，不改指南正文与手册正文）：

- 根 AGENTS 第 2 节"生成资产"行与第 5 节"生成文件不手改"行同步主工作区标定例外（结构不手改 / 标定值可手调 / 重生成 review 恢复）。
- 根 AGENTS 第 6 节参数归属行改为按任务核对 A/B 实际参数入口：轮径/传动/耦合/位置读取生成物；轮组极速来源在对应 A/B 工厂与生成常量核对，与独立驾驶限速分开。当前数字在 research §8.2 明确属于 main 调研快照，不把 main 的 5.12 写成本 f927585 worktree 源码值。普通驾驶手感/驾驶限速调参不因此强制读接入指南的规则保留。
- README 生成段"修改输入后…不手改生成 Java"改为上述结构/标定区分；段末只用"接入流程见 [CTRE 底盘接入](...)"导航，不再写"任务先读"触发句。
- `docs/guidance/calibration.md` 第 3 节参数回写段开头按主工作区同段区分：标准输入支持的身份/几何写回输入；增益/实测极速等 TunerConstants 标定值生成后可人工更新、重生成 review 恢复。其余旧分支正文与新入口保留。

### 1.6 r8 子系统 AGENTS 重写为通用开发规则（用户纠正）

用户指出：子系统 AGENTS 应主要讲 subsystem 架构（目录规范和要求），CTRE 设备要求按需读取；r7 把 AGENTS 范围收窄成 CTRE 选文规则，应更通用泛化。用户同时要求 prompt 和文档直接说事实，删重复的防御性表述。

r8 范围（重写子系统 AGENTS 与入口同步，不改手册正文、接入指南正文、Java 骨架）：

- **FR-014 重写**：把 `src/main/java/frc/robot/subsystems/AGENTS.md` 从"子系统 CTRE 选文规则"重写为"子系统开发规则"，四节：①目录与职责（含文件布局与 IO 实现选择——Subsystem/Config/Assembly/IO 接口及对应实现，IO 按设备和模式选择，Vision 仿真复用真实读取端，不把底盘文件命名当成所有模块唯一实现）；②周期与运行模式（输入只读一次、需位姿时读 Localization、运动命令 end/interrupt 停止运动输出并释放灯效句柄、灯效联盟色/健康任务跨禁用持续由 lights/AGENTS 维护、模式先定再建设备、REPLAY 恢复原始输入、后台线程只复制缓存）；③设备相关文档；④模块导航。CTRE 降为③中的一节：普通 CTRE 电机读电机手册；底盘生成/装配/标定/轮组参数源（含 DriveConfig）读手册和接入指南；仅整车模型读接入指南。
- 保留首次在技术建议前完整读当前 worktree 对应文档、委派时交代路径、不可读时暂停当前任务等必要要求，合并成一段简洁文字。CAN 操作只给手册章节链接；API 清单和验收操作详情放对应文档或 test-plan。Phoenix 专属诊断约定留底盘规则。PhotonVision 和 CANdle 灯效不因这个父规则强制读电机手册。
- 详例由 module-template 维护，共用 AGENTS 摘要规则并链接模板，各模块 AGENTS 只补各自专属规则。
- 根 AGENTS 第 6 节现有"新机构"行改为"新增/修改 subsystem"，先读列加入子系统 AGENTS（共用规则）与模块模板（详例）两个入口；CTRE 行保留但改为"按设备文档规则选文"。docs/AGENTS 非自动加载说明、development、module-template、frc-debug 等入口按同一职责更新：从 CTRE 专用触发改为通用 subsystem 规则 + CTRE 设备文档按需读取。
- 手册与接入指南的技术正文、Java 骨架不变。

**规则变化记录**：用户本轮授权"目标清楚的简单文档/规则入口/导航调整直接实施，最后用户验收；已有 Full/Lite 任务中的简单修正同步记录即可；保留原有重大控制、硬件、公共与日志契约改动的分类规则"。此偏好已写入根 AGENTS §0 与 `docs/guidance/spec-driven-development.md` §3 Fast path 说明。r8 实施项（子系统 AGENTS 重写、根第 6 节与入口同步）已按此授权直接执行；静态验收 35 项通过，行为验收 14 例已执行未通过（B/G/H/K/L 失败），最终用户验收待进行。

### 1.7 r10 仿真边界与验收分工（用户需求）

用户需求：子系统 AGENTS 要明确 Sim IO 只负责模拟机构，CTRE 电机/控制器行为使用 CTRE 官方 sim；REAL/SIM 要共用实际控制逻辑，避免两条独立分支。参考父目录 AdvantageKit6766 的 hood/flywheel。

r10 范围（子系统 AGENTS 加仿真边界短节 + 入口同步，手册仅补 §5.2 检查项，其余正文与 Java 骨架不改；接入指南正文/vendordeps/生成输入不改）：

- **FR-015 仿真边界**：子系统 AGENTS 加"仿真边界"短节（约 3 条 + 闭环链 + 验收原则），通用于全部子系统。机构/环境物理由 Sim IO 或独立物理模型负责，厂商设备行为用官方仿真（CTRE 是具体例子：`TalonFXSimState`）。REAL/SIM 通过继承或组合复用设备配置、控制请求、单位转换、状态信号读取；Sim IO 不重写 PID/MM/Follower/设备限流，也不把目标写成传感器反馈；正常共享控制层 PID 不在此禁令。闭环链：共用 IO 下发请求 → 官方设备仿真输出电压/电流 → 机构模型积分 → 按物理传动比回填 RawRotorPosition 和 RotorVelocity（远端传感器也更新其官方 SimState）→ 共用 IO 读取反馈。SIM 可创建厂商桌面仿真设备；真实硬件仅 REAL 且 commissioning 成立时创建；REPLAY 不建设备。验收应确认经过同一配置/请求/反馈链能发现配置/控制错误；理想运动模型只能验证上层逻辑，不可当 Phoenix 控制链验收。
- module-template.md 与 development.md 的 Sim IO 段落指向共用"仿真边界"；模板内简单 Sim 是输入输出示意，不能复制为 CTRE 控制验收实现。CTRE 手册 §5.2 检查项加一个短条目链接共用边界。根入口已有通用子系统导航，无需扩大改动。
- **证据**：AdvantageKit6766 commit `dbbac622`，`HoodIOSim extends HoodIOTalonFX`、`FlywheelIOSim extends FlywheelIOTalonFX`，共用 superclass 配置/`setControl`/`readInputs`，Sim 获取 `getSimState().getMotorVoltage` 交给 `DCMotorSim`/`FlywheelSim` 算机械运动再回填 rotor 状态。官方 [simulation-intro](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/simulation/simulation-intro.html)：simulation logic only interacts with SimState and physics simulator；RawRotorPosition 和 RotorVelocity 都要更新。26.70.0-alpha-2 sources jar 的 `com/ctre/phoenix6/sim/TalonFXSimState.java` 证实上述 API。1678-2026 commit `0f403dd8` `MotorIOTalonFXSim` 继承真实后端对接 MechanismSim；2910-2026 commit `921c85bf` `MapleSimSwerveDrivetrain` 的 `TalonFXMotorControllerSim` 桥接官方状态与机械模型；254-2025 commit `ae1aa582` `ElevatorSensorIOSim` 使用官方传感器 SimState 复用真实读取。采用职责划分，不搬通用基类、Maple/后台线程或旧包名。
- **当前实际差异**（只在 research/report 记录，规则不写豁免）：主项目 `DriveIOSim` → `PhysicsWorld` 直接吃轮组目标，`updateAngle`（104–110 行）自行计算转向速率、`stepContact`（121 行）自行用 `450*(targetSpeed-wheelSpeed)` 生成控制力、`updateMotor` 自行算电机电压/电流，尚未经过 Phoenix 仿真设备/共用请求反馈链；物理真值独立仍正确，但不等于已验收 Phoenix。主项目 `ElevatorIOSim` 是 WPILib `ElevatorSim` mock，`ElevatorAssembly` 没有真实 CTRE IO；可验证上层实验，不具备 CTRE REAL/SIM 一致性证据。本工作树较早，没这个机构，记录为主工作区观察而非此 worktree 源码事实。`docs/reference/templates/Mechanism.java.template` 的简单 Sim 同样是接口示意。本轮只调整文档说明，运行源码和 template 代码保持现状。

### 2.1 当前实现（证据：本 worktree 源码）

- `vendordeps/Phoenix6.json`：`26.70.0-alpha-2`，`wpilibYear: 2027_alpha7`，Java 依赖 `com.ctre.phoenix6:wpiapi-java:26.70.0-alpha-2`，JNI 平台含 `linuxsystemcore`。
- `src/main/java/frc/robot/generated/TunerConstants6766.java`：steer/drive 闭环输出均为 `ClosedLoopOutputType.Voltage`（40/43 行）；steer 反馈 `FusedCANcoder`（52 行）；`CANBus(CANPort.CAN_S1)`（82 行）。
- `src/main/java/frc/robot/subsystems/drive/DriveConfig.java`：`DriveModel` motor=`"Falcon500"`、`canFd=true`、`proLicensed=false`（82/96/97 行）；CombatA/CombatB `commissioned=false`（54/67 行）。`odometryHz()` canFd→250 否则 100（41-46 行）。**`motor="Falcon500"` 是未测量示例占位（commissioned=false），6766 实际行走电机为 Kraken X60；不把 worktree 占位当实机硬件证据，手册不以 worktree Falcon500 示例推断实机型号/授权/负载。**
- `DriveIOPhoenix.configureSignals()`（65-89 行）：电气信号（MotorVoltage/StatorCurrent ×8）50Hz → `drivetrain.optimizeBusUtilization()` → 温度 5Hz → 原始 yaw/RotorPosition/steer Position `odometryHz`（250Hz）。DAQ 回调 `captureSample`（91-135 行）用 `getRotorPosition()`/`getPosition()`/`getYaw()` 默认 refresh 取缓存对象，注释"DAQ 只复制已缓存的信号，不在回调刷新硬件"。
- `ModuleRequest`（262、318-329 行）：native `SwerveRequest`，`DriveRequestType.Velocity` / `SteerRequestType.Position` / `withUpdatePeriod(0)` / `withEnableFOC(proLicensed)`。此 `withUpdatePeriod(0)` 是 native module 计算参数，与 motor control `UpdateFreqHz=0` 不是同一概念。

### 2.2 调研依据

CTRE 官方文档/API（含版本化源码 jar 内符号）、AdvantageKit6766 参考仓库（Phoenix 26.2.0）、三队源码的逐条证据见 [调研](research.md)。采纳语义不搬统一基类或线程体系；官方同一家文档与源码交叉核对计为一组依据，三队源码只佐证做法不当作独立官方来源，硬件收益未实测。

## 3. 拟议方案

### 3.1 最终行为

新增 `docs/guidance/ctre-motor-best-practices.md`，5 个一级章节：(1) 适用与选型、(2) 配置与单位、(3) CAN 与采样、(4) 控制请求与同步、(5) 工程接入与检查。Follower 与 Remote/Fused/Sync CANcoder 纳入第 3 章子节。每章区分官方约束/项目建议/条件/未实车，但不强制每节齐四标签或每句贴重复标签。手册正文按手册大纲写，不按 Full spec 模板。

手册给出**项目默认选择与例外**（r9 据用户需求更新选择原则：默认有 Pro 授权，按机构需要稳定的位置、速度、输出或扭矩选择控制；开环按用途区分——允许性能随供电下降的输送机构用 DutyCycle，重视输出一致性的吸取机构用 Voltage；indexer 等对速度不敏感的普通输送用 `DutyCycleOut`，intake 吸取滚筒用 `VoltageOut`；电梯/翻折/摆臂位置规划用 `MotionMagicVoltage` 或 `MotionMagicTorqueCurrentFOC` 含重力前馈；shooter 飞轮优先评估 `VelocityTorqueCurrentFOC`，需要加速度/jerk 限制才 `MMVelocity`；外部逐周期轨迹不叠 MM；FOC 与 MM 不互斥；FOC 团队标准默认 Pro 设备支持显式 true，TorqueCurrentFOC 自带 FOC 无 EnableFOC 开关；`UseTimesync` 不是默认 true；Java 骨架 `VoltageOut` 示范改 `EnableFOC=true` 匹配团队默认 Pro；worktree proLicensed=false 保留快照事实但不据此决定新机构默认授权。控制模式/FOC/单位/timesync 等旧 r4 已批准范围保留；CAN 关键选择 r5 已批准）。频率按用途/时效预算给起点：当前底盘 native 250 / 电气 50 / 温度 5；新机构主控 100Hz 涉及控制判断的输入按时效设频，不一律 250/100；follower 官方 ≥20Hz 是底线，目标响应按机构决定，不照抄 60 或 1000。

**CAN 信号操作（r5 已批准）**：目标是满足控制/定位/Follower/Remote/日志所需信号时效，SystemCore 上不以利用率越低越好为目标；显式配置业务和设备间依赖的发布频率仍必要，不把状态发布、主机 refresh、板载闭环、请求发送混为一谈；普通 CTRE 电机调用 `optimizeBusUtilization` 是条件式——列依赖/诊断清单 → 显式设所需频率 → 核实实际频率/总线与数据时效 → 有负载/时效证据或明确负载预算收益才 optimize → 使用后复核依赖/实际频率/诊断；默认保留厂商普通诊断发布，按用途设频，必要依赖即使主控不读也须发布，高频诊断/SysId 需显式保留；现有 native Swerve 的 optimize 不改 Java 也不判为错误。详见 [plan §1.6](plan.md)。

**读取机制**：把"任务识别 → 入口规则 → 实际读手册 → 应用/留痕 → 委派/新上下文重新保障 → 验收"讲具体：

1. **任务识别（语义+代码证据，不只匹配关键词）**：新增 CTRE 电机/机构 IO、选控制模式、改 TalonFX/FXS 配置/跟随器/远端反馈/CANcoder/Pigeon 参与运动设备/底盘采样、改信号设频/optimize/request 发送频率/FOC/MM/timesync/电流限制/生成 CTRE 输入/Phoenix 依赖，或对此做诊断/建议，都触发；即使用户没说 CTRE，也按受影响 IO/Assembly/Config/依赖/生成输入判断。触发证据示例：`com.ctre.phoenix6` 的运动设备/`controls`/`configs`/`swerve` 及 `setControl`/`setUpdateFrequency`/`optimize`/`Follower`（`MotionMagic`/`FOC`…）。反例：仅 `CANdle` 灯效非电机手册范围；`GatedTrajectoryFollower` 是纯轨迹算法不是 Phoenix `Follower`；纯 PhotonVision/定位算法不涉及 CTRE 电机边界。"新增机构"未指定供应商：先读现有 Config/Assembly/IO 确认设备方案；拟采用 CTRE 时，在做控制/信号设计选择之前读手册。
2. **入口规则与必读时点**：根 AGENTS 显式写条件式必读；需求调研/方案设计开始前作一次任务判定，命中即从当前任务 worktree 根读取 `docs/guidance/ctre-motor-best-practices.md`；进入实施/诊断发现范围新增 CTRE 也立即读，再提出相关设计/修复。
3. **实际读真实本地手册**：首次触发读完整手册；本会话后续按章节查阅不重复全读；按实际 vendordeps 版本核对所用 API。目录索引/链接/旧 spec/模型记忆不代替实际 Read。工作区切换/子 agent 新会话、手册更新或关键上下文丢失时重新确认读了对应版本。
4. **应用与留痕**：实际读取后在 Full/Lite 技术方案记录"命中原因/手册路径/相关章节/适用规则与选择理由"；Fast path 只在交付简述。
5. **委派与新上下文**：常规 TRAE/Claude 从已有规则入口得条件式指令；CLI `--bare`/非自动加载工具，任务 prompt bootstrap 显式要求 Read 根 AGENTS 及相关规范。主 Agent 先判定 CTRE 范围；交新子 Agent 时 prompt 含当前 worktree 绝对路径、明确任务、根规则读取要求、手册准确路径与先读要求，子 Agent 也须实际读。新上下文交接携带任务范围、手册路径/版本依据与关键规则摘要；未保留实际阅读内容/来源或手册变化则重新读。
6. **缺文件处理**：见 [plan §1.10](plan.md) 选文流程的缺文件两分支（路径错误可恢复：定位当前 worktree 预期手册绝对路径读完整正文后继续；真正不可读：报告缺口、暂停相关方案与实现）。

根 AGENTS 条件式规范（r5 已实施）、完整步骤表与只读子 Agent prompt 示例见 [plan §1.10](plan.md)。r7 将完整规则从根 AGENTS 第 6 节迁移到 `src/main/java/frc/robot/subsystems/AGENTS.md`，根第 6 节改为短导航（见 §1.4/FR-013）。r8 重写子系统 AGENTS 为通用开发规则——架构在前，CTRE 降为设备要求一节，入口从 CTRE 专用改为通用 subsystem（见 §1.6/FR-014）。

导航改动（r5/r6 已落地 8 处影响文件 + CLAUDE 验证不变；r7 在此基础上将完整规则迁移到子系统 AGENTS，各路由文件引用改为指向子系统 AGENTS，详见 [plan §1.12](plan.md)）：6 个规范路由文件修改相关规范段落（根 AGENTS 任务表加条件式必读行、docs/AGENTS 新会话核对补条件说明、development/module-template/drive AGENTS/frc-debug 先读段写入触发与必读时点），README/ctre-integration 仅加导航链接；CLAUDE 保持 `@AGENTS.md` 单一入口。

### 3.2 不变化

- Subsystem/Config/Assembly/IO、Localization、SIM/REPLAY、日志契约、设备/模式边界、依赖均不变；
- r5 范围：不改 `ctre-integration.md` 正文（仅末尾加链接）；
- r6 范围：迁移 `ctre-integration.md` 到 `docs/guidance/` 是位置与入口同步，不改其正文职责划分。
- r7 范围：规则文件迁移与入口同步，不改手册正文、Java 骨架、接入指南正文、vendordeps、生成输入。
- r8 范围：重写子系统 AGENTS 为通用开发规则与入口同步，不改手册正文、接入指南正文、Java 骨架、vendordeps、生成输入。
- r10 范围：子系统 AGENTS 加仿真边界短节 + module-template/development/手册 §5.2 入口同步，手册仅补 §5.2 检查项，其余正文与 Java 骨架不改；接入指南正文、vendordeps、生成输入、运行源码、template 代码不改。

### 3.3 验收形态

本任务验收为文档/导航阅读检查 + API 代码骨架可编译性检查（提取文档实际 Java 块到项目外临时目录，用 Java 25 与项目实际 resolved compileClasspath 执行 javac，记录实际命令和结果，不运行硬件）+ 条件式必读机制行为验收（FR-010，实施后由独立只读 Agent 测真实平台文件读取，核对指向当前任务 worktree 预期手册绝对路径并成功返回完整正文）。实车 CAN/FOC/固件/负载、Win/Linux 行为列为待验证。验收通过后才创建 `report.md`。

r6 新增验收（FR-011/FR-012）：FR-011 静态迁移验收（文件唯一/全部活跃链接/三事实/main 保留/源正文只允许迁移链接与互链变化/手册 Java 块逐字未变）；FR-012 条件式命中用独立只读 CLI Read/Glob/Grep 验证，实际完整正文在建议前，日志/tmp，场景 F/G/G2/H/I + 根规则改变后原 A-E2 复测。test-plan 最终须静态迁移检查通过才能 FR-011 通过。详见 [test-plan](test-plan.md)。

r7 新增验收（FR-013）：静态验收——完整 CTRE 选文规则只存在 `src/main/java/frc/robot/subsystems/AGENTS.md` 一处，根 AGENTS 第 6 节为短导航；全部活跃引用指向子系统 AGENTS；三类选文一致；接入指南迁移正文与 Java 骨架逐字未变。行为验收——首次读根→子系统 AGENTS→所需文档→相关技术建议的实际 Read 时序，沿用 A/B/C/D/E1/E2/F/G/G2/H/I 十一例在 r7 最终实现后执行；正例完整读取子系统规则，D 纯算法不额外强制读。详见 [test-plan](test-plan.md)。

r8 新增验收（FR-014）：静态验收——子系统 AGENTS 标题与结构改为通用开发规则（架构在前、CTRE 为设备一节）；根第 6 节"新机构"行改为"新增/修改 subsystem"含共用 AGENTS 与模板两个入口；入口从 CTRE 专用改为通用 subsystem；手册正文与 Java 骨架逐字未变。行为验收——14 例已执行（11 例复测 + J/K/L 非 CTRE 架构正例与读文负例），结构 10/14 通过、语义 9/14 通过，整体未通过。详见 [test-plan](test-plan.md) 与 [report.md](report.md)。

r10 新增验收（FR-015）：静态验收——子系统 AGENTS 含"仿真边界"节（3 bullets + 闭环链 + 验收原则）；module-template/development Sim IO 段落指向该节；手册 §5.2 含短检查项；手册其余正文与 Java 骨架逐字未变。不新增行为验收场景（r10 是规则入口同步，r8 行为验收覆盖通用 subsystem 入口发现）。详见 [test-plan](test-plan.md) r10 节。

## 4. 需求与验收

| ID | 需求 | 可判定的验收标准 | 验证方式 |
| --- | --- | --- | --- |
| FR-001 | 新增手册文件 `docs/guidance/ctre-motor-best-practices.md`，含 [plan §1.4](plan.md) 的 5 个一级章节，每章一句目的 | 文件存在；5 个一级章节齐全；Follower/Remote 在第 3 章子节；无独立"已知差异百科"章 | 阅读检查 + `rg '^## '` 章节标题 |
| FR-002 | 手册代码骨架（写在 [plan §1.8](plan.md) 作为方案，批准后落入手册）使用 Java25/Phoenix 26.70.0-alpha-2 API，`getConfigurator().apply`、`VoltageOut.withOutput`，类型来自本项目依赖，不实例化真实设备；`initialize` 只完整 apply+显式设频+失败 `isOK()` 检查，**不无条件 `optimizeBusUtilization`**；可选方法 `optimizeUnusedSignals()` 单独给出条件说明；含 Follower 三种依赖示例、`refreshAll`、`getAppliedUpdateFrequency` 核实；不新增"项目默认布尔开关"架构 | 骨架引用的类/方法在 sources jar 内存在；提取实际 Java 块到项目外临时目录用 Java 25 + 项目 compileClasspath 执行 `javac` 通过 | 临时 `javac` 编译；jar 内符号核对；编译失败须修示例 |
| FR-003 | 手册区分官方约束/项目建议/条件/未实车；官方事实带版本化源码 jar 内符号或版本化 Maven 路径，可逐条追溯 | 每条官方约束可追溯到 jar 内文件/符号或版本化 Maven 路径；官方同一家文档+源码交叉核对计为一组依据 | 阅读检查 |
| FR-004 | [plan §1.9](plan.md) 列出的 8 处导航链接存在且路径正确；CLAUDE 保持 `@AGENTS.md` | 每处引用存在且相对路径正确；CLAUDE.md 仍只有 `@AGENTS.md` | `rg` 链接 + 阅读检查 |
| FR-005 | 手册说明控制选择、信号清单（发布者/信号/用途含设备间依赖/频率及理由/读取或 DAQ 归属）、授权与验收写在 Full/Lite 任务 plan 或 Lite spec "技术方案"，符合 AGENTS Fast path 的改动继续不建 spec、交付简述适用规则/改动/验证，不因手册新增单独 spec/审批门槛 | 手册第 5 章含记录位置说明；不强制塞 IO 类头或 Config 注释；不新增通用模板/注册表 | 阅读检查 |
| FR-006 | 手册含"未来新增 CTRE IO 合规检查项"清单，跟对应规则不独立成百科 | 清单存在且可逐条对照 | 阅读检查 |
| FR-007 | 手册明确不在已确认总线/授权/固件条件下不默认启用 timesync/DynamicMM；不改现有硬件参数；不否认 SystemCore 数据采集能力 | timesync 章节含前提条件与"本任务不改变"声明；SystemCore `waitForAll` 全总线可用列为官方明确，高级控制前提列为 research 证据缺口 | 阅读检查 |
| FR-008 | 手册讲 DAQ getter refresh 正确约定，列为 research 后续单独修复任务，本任务不改 Java | 章节存在；明确列为后续核查项，不要求本任务改 DriveIOPhoenix | 阅读检查 |
| FR-009 | 条件式必读机制写入 6 个规范路由文件：r7 前根 AGENTS 作为权威入口定义完整规则；r7 后完整规则迁移到 `src/main/java/frc/robot/subsystems/AGENTS.md`，根 AGENTS 第 6 节改为短导航（见 FR-013）。docs/AGENTS 补 `--bare`/非自动加载工具 bootstrap 要求，development/module-template/drive AGENTS/frc-debug 在自身职责范围内显式触发并引用子系统 AGENTS 规则，整体覆盖四要素 | r7 前：根 AGENTS 含完整四要素；r7 后：子系统 AGENTS 含完整四要素，根第 6 节为短导航；其余 5 个路由文件在自身职责范围内显式触发并引用子系统 AGENTS 而非各自复制全文；不宣称 import 自动强制全模型已读；不新增 hook/哈希/自建拦截器 | 阅读检查 + [plan §1.10](plan.md) 步骤表与规则对照；r7 静态验收见 FR-013 |
| FR-010 | 行为验收用新会话/独立只读 Agent 测试真实平台文件读取（Read 或可观测的文件读取命令）：手册读取发生在 CTRE 技术建议之前；正例（明确 TalonFX follower、代码命中 DriveIOPhoenix 信号频率、`--bare` 委派）实际读手册并用到规则，反例（纯 GatedTrajectoryFollower/PhotonVision/CANdle 不强制读）与路径失败两分支（错误指向可恢复：定位当前任务 worktree 预期手册绝对路径并读完整正文后继续；真正不可读：报告缺口暂停 CTRE 方案与实现） | 每例独立会话、CLI 限定 Read/Glob/Grep 采集证据、日志项目外；读取调用目标指向当前任务 worktree 预期手册绝对路径并成功返回完整正文，另一 worktree 同名文件可读不算本任务已读 | [test-plan](test-plan.md) §4 场景 A-E2；已由主 Agent 实际执行，结果见 [report.md](report.md) |
| FR-011 | 把 `docs/ctre-integration.md` 完整迁移到 `docs/guidance/ctre-integration.md`，保留四章，不留旧路径兼容副本/软链；迁移源用实施时 main 当前正文（e57e574 仅调研快照）；保留三事实（见 §1.3）；生成脚本一次生成 A/B 两份，重生成核对两台车人工标定值；所有活跃入口同步新路径；手册互链保留 | 迁移唯一（旧路径消失）；所有活跃链接指向新路径；三事实保留；源正文只允许迁移链接与互链变化；手册 Java 块逐字未变；未变 Java 块只比较已编译源 | [test-plan](test-plan.md) 静态迁移验收节 |
| FR-012 | r7 前根 AGENTS 第 6 节定义唯一完整选择规则；r7 后完整选择规则迁移到 `src/main/java/frc/robot/subsystems/AGENTS.md`，根第 6 节短导航指向子系统 AGENTS。三类选文：一般 CTRE 运动电机任务读完整电机手册；底盘生成/装配/标定回写类任务读两文（见 §1.3 参数归属）；仅整车物理模型读接入指南。反例：纯轨迹算法容差、PhotonVision、CANdle 灯效、仅改路线点而不改底盘模型不新增接入指南必读。读取失败按 [plan §1.10](plan.md) 缺文件两分支处理。入口完整清单见 [plan §1.11](plan.md) | r7 后：子系统 AGENTS 含完整三类选文规则；根第 6 节短导航；入口规范路由文件在职责内含短触发/必读时点/子系统 AGENTS 引用；人类索引与手册互链只检查路径准确；参数归属准确（具体数值在 research）；正例 F/G 实际读接入指南与电机手册两文并用到规则，G2 仅改整车物理模型只读接入指南；反例 H 仅读电机手册；失败 I（接入指南真实权限拒绝，电机手册可读）仍暂停相关底盘方案；根/子系统规则改变后原 A-E2 复测 | [test-plan](test-plan.md) §4 场景 F/G/G2/H/I；r7 静态验收见 FR-013 |
| FR-013 | 新建 `src/main/java/frc/robot/subsystems/AGENTS.md`，把根 AGENTS 第 6 节完整 CTRE 选文规则迁移到该文件；根第 6 节改为短导航；全部活跃引用同步指向子系统 AGENTS；Choreo/PhysicsWorld/生成输入位于 subsystems 目录外，通过根短导航和对应 guidance 入口进入子系统规则；委派时父 prompt 含 worktree+根 AGENTS+子系统 AGENTS+必读文档准确绝对路径与先读要求；`--bare` 先读根短入口再完整读子系统规则 | 完整规则只存在子系统 AGENTS 一处；根第 6 节为短导航不含完整规则；全部活跃引用准确指向子系统 AGENTS；三类选文一致；接入指南迁移正文与 Java 骨架逐字未变；行为验收 A/B/C/D/E1/E2/F/G/G2/H/I 在 r7 实现后执行，正例完整读取子系统规则 | [test-plan](test-plan.md) r7 静态验收节 + 行为验收 A-I |
| FR-014 | 重写 `src/main/java/frc/robot/subsystems/AGENTS.md` 为通用子系统开发规则：①目录与职责（独立包、Subsystem 持有资源、Config 不可变、Assembly 按模式选 IO、设备访问在 IO、RobotContainer 装配、文件布局与 IO 实现选择）；②周期与运行模式（输入只读一次、需位姿时读 Localization、运动命令 end/interrupt 停止输出并释放灯效句柄、灯效联盟色/健康跨禁用持续、模式先定再建设备、REPLAY 恢复原始输入、后台线程只复制）；③设备相关文档；④模块导航。CTRE 降为③中一节（三类选文保留）。保留读文档/委派/不可读暂停要求合并成一段。根 AGENTS 第 6 节现有"新机构"行改为"新增/修改 subsystem"加共用 AGENTS 与模板两个入口；docs/AGENTS、development、module-template、frc-debug 入口从 CTRE 专用改为通用 subsystem + CTRE 设备按需。手册/接入指南正文、Java 骨架不变 | 子系统 AGENTS 标题改为"子系统开发规则"；架构在前、CTRE 为设备一节；通用架构规则只存在子系统 AGENTS 一处；根第 6 节"新机构"行改为"新增/修改 subsystem"含两个入口；任意 subsystem 任务经根导航可发现共用规则；非 CTRE 子系统（视觉、灯效、普通机构）不因父规则强制读电机手册；CTRE 三类选文保留一致；手册正文与 Java 骨架逐字未变 | [test-plan](test-plan.md) r8 静态验收节 + 行为验收（含非 CTRE 架构正例与读文负例） |
| FR-015 | 子系统 AGENTS 加"仿真边界"短节（约 3 条 + 闭环链 + 验收原则），通用于全部子系统；module-template/development Sim IO 段落指向共用边界；CTRE 手册 §5.2 加短检查项链接共用边界。Sim IO 只负责模拟机构，厂商设备行为用官方仿真；REAL/SIM 复用设备配置/请求/反馈，Sim IO 不重写 PID/MM/Follower/限流，也不把目标写成传感器反馈；正常共享控制层 PID 不在此禁令。闭环链覆盖请求→设备仿真→机构模型→SimState 回填→反馈。SIM 可创建厂商桌面仿真设备；REAL 且 commissioning 才建真实硬件；REPLAY 不建。验收应确认同一配置/请求/反馈链能发现配置/控制错误；理想运动模型不可当 Phoenix 控制链验收 | 子系统 AGENTS 含"仿真边界"节（3 bullets + 闭环链 + 验收原则）；module-template/development 指向该节；手册 §5.2 含短检查项；手册仅补 §5.2 检查项，其余正文与 Java 骨架逐字未变 | [test-plan](test-plan.md) r10 静态验收节 |

## 5. 实施与未决问题

### 5.1 实施顺序

r7 评审确认后，按 [plan §1.12](plan.md) 的迁移流程与 [任务清单](tasks.md) 实施 FR-013（规则文件迁移与入口同步）。r8 已实施完成，按 [plan §1.13](plan.md) 的重写流程与 [任务清单](tasks.md) 实施 FR-014（子系统 AGENTS 重写为通用开发规则与入口同步）；静态验收 35 项通过，行为验收 14 例已执行未通过（B/G/H/K/L 失败），最终用户验收待进行。r9 已实施手册选择原则与 Java 骨架 EnableFOC 示范修正。r10 按 [plan §1.15](plan.md) 实施 FR-015（子系统 AGENTS 仿真边界短节 + module-template/development/手册 §5.2 入口同步）；旧 r5-r9 历史结果保留，本轮检查待协调者完成。r5/r6/r7 的实施与验收结果见 [report.md](report.md)。

### 5.2 已处置的未决项

- **SystemCore timesync/DynamicMM 前提**：26.70 changelog 明确 SystemCore 全总线 `waitForAll`/`refreshAll` 可用、Phoenix6 与 WPILib 同 timebase、timesync active devices 跨总线同步——官方明确的数据采集能力。但 `UseTimesync`/DynamicMM 所有硬件前提（SystemCore 内置总线能否完整代替 CANivore）未直接确认，是 research 证据缺口。方案：未确认前不默认启用，本次文档交付不等实机，也不否认 SystemCore 能力。见 [research §1.6](research.md)。
- **DAQ getter refresh 语义**：`DriveIOPhoenix.captureSample` 用 `getXXX()` 默认 refresh 与注释"只复制"存在语义差异。方案：手册讲正确约定（默认 refresh 触发缓存刷新；`getXXX(false)` 仅在已由输入阶段或 native DAQ 刷新数据的前提下复制），列为 research 后续单独修复任务，本任务不改 Java。见 [research §4.1](research.md)。
- **AdvantageKit6766 feeder 未显式 DutyCycle**：静态证据显示 leader 未显式订阅 DutyCycle 但 follower 是 DutyCycleOut；同帧最高频可能带升。方案：手册列"不应照搬"反例跟 Follower 规则，不断言实车必坏。见 [research §2.3](research.md)。
- **frc-debug 先读加链接**：作为推荐方案的一部分整体 review，加条件"涉及 CTRE 设备/信号/请求时先读手册"。
- **Agent 入口与读取机制**：TRAE 本会话根 AGENTS 通过 workspace 规则加载；Claude 常规会话根 CLAUDE 为 `@AGENTS.md`，官方支持 import；其他 Agent 不能假设均自动加载。`docs/AGENTS.md` 新会话核对已明确 Claude 用 `/context all` 核对、`--bare` 跳过 CLAUDE 自动加载须显式要求读根规则。r3 仅做链接计数不足以验证 agent 实际读取。方案：6 个规范路由文件写入条件式必读+委派责任（FR-009），行为验收用独立只读 Agent 测真实 Read（FR-010）。development 是唯一开发主流程；4 skill 是任务操作流程。详见 [research §6](research.md)。
- **CAN 关键选择（r5 已批准）**：用户 2026-12-05 原话批准手册方向及 CAN 取舍——普通 CTRE 电机 `optimizeBusUtilization` 改条件式（列依赖 → 显式设频 → 核实实际频率/总线与数据时效 → 有负载/时效证据或明确负载预算收益才 optimize → 使用后复核）；默认保留厂商普通诊断发布；必要依赖即使主控不读也须发布；现有 native Swerve 的 optimize 不改 Java 也不判错误。骨架 `initialize` 不无条件 optimize，拆出可选 `optimizeUnusedSignals()` 单独给条件。SystemCore 调研结论（A-G）作为 research 必要依据，手册 CAN 节只写简短实际结论。详见 [research §7](research.md)。

## 6. 修订与交付

| Revision | 决策结果 | 用户确认 |
| --- | --- | --- |
| r1–r3 | 初版至独立读者复查：范围/大纲/频率起点/记录位置/API 示例/编译验收/规则入口先读等迭代 | 待 review |
| r4 | 据用户"讲清楚怎么让 agent 正确读取手册"修订：6 规范路由文件写条件式必读+委派责任；新增 FR-009/FR-010；缺文件分两分支；8 影响文件区分规范路由/人类索引 | 待 review |
| r5 | 用户 2026-12-05 原话批准手册方向及 CAN 关键选择修改。CAN 取舍改条件式；骨架拆 `optimizeUnusedSignals()`；补 Falcon500 占位区分。本轮实施手册 + 6 规范路由 + 2 人类索引 | 已确认（approved/implemented） |
| r6 | 用户要求"ctre-integration 迁移到 guidance/ 并保证 agent 命中"。新增 FR-011 迁移、FR-012 条件式命中；plan 补 §1.11 步骤表与逐文件改动；research 补 §8；tasks/test-plan 同步 | 已确认（approved/implementing，2026-12-06"可以执行"） |
| r7 | 用户意见：完整 CTRE 选文规则放子系统 AGENTS 而非全局，因为 CTRE 设备操作都在 subsystem IO 里。协调者认可。新增 FR-013 规则文件迁移；根 AGENTS 第 6 节改为短导航；全部活跃引用指向 `src/main/java/frc/robot/subsystems/AGENTS.md`；行为验收 Read 时序改为根→子系统 AGENTS→所需文档→技术建议；沿用十一例在 r7 实现后执行 | 已确认（approved/implemented，2026-12-06"好的，执行吧"） |
| r8 | 用户纠正：子系统 AGENTS 应主要讲 subsystem 架构，CTRE 降为设备要求一节；r7 把范围收窄成 CTRE 选文规则，应更通用泛化；删重复防御性表述。新增 FR-014 重写子系统 AGENTS 为通用开发规则（目录与职责含文件布局/周期与运行模式/设备相关文档/模块导航）；根第 6 节"新机构"行改为"新增/修改 subsystem"加共用 AGENTS 与模板两个入口；入口从 CTRE 专用改为通用 subsystem + CTRE 设备按需；补非 CTRE 架构正例与读文负例；r7 实测 26 项静态通过、十一例九项结构检查通过 B/G 失败、整体行为验收未通过、独立语义复核未执行。r8 实测 35 项静态全通过、148 条链接存在、43 项 G/P/T 逐项判定无遗漏；14 例行为验收已执行，结构 10/14 通过（B/G/K/L 漏读）、语义 9/14 通过（B/G/H/K/L 失败），整体行为验收未通过。初轮独立评审混入 r7 的 26 项统计、错引 C/H 句子，已由独立 GLM 按实际规则文件和日志修正。用户同时授权：目标清楚的简单文档/规则入口/导航调整直接实施最后验收，已写入根 AGENTS §0 与 spec-driven-development.md §3 Fast path 说明 | implementation-complete / verification-incomplete（用户 2026-12-06"执行，另外这种简单的改动就不用找我了，最后找我验收就行"） |
| r9 | 用户需求：默认团队有 Pro 授权，能用好的控制就用好的控制；开环按用途/重要性选择（indexer 用 duty cycle，intake 滚筒用电压）；泛化原则简单描述。最小调整手册开头、§1.2 Voltage vs DutyCycle、§1.3 选择原则与机构选择表、Java 骨架 `VoltageOut` 示范改 `EnableFOC=true` 并简化注释；worktree proLicensed=false 保留快照事实但不据此决定新机构默认授权。同步 spec/plan/tasks/test-plan/report 当前选择原则与 r9 简短变更记录。旧 r5-r8 历史结果保留；现有行为验收未通过历史状态如实保留，本轮检查先记待协调者验证；无需扩展批准记录、冗长流程或重复限制。实现源代码、依赖和硬件配置不属于本轮范围 | 简单文档修正已授权直接实施（用户授权"目标清楚的简单文档/入口调整直接实施最后验收"）；implementation-complete / 文档检查完成 |
| r10 | 用户需求：子系统 AGENTS 明确 Sim IO 只负责模拟机构，CTRE 电机/控制器行为用 CTRE 官方 sim；REAL/SIM 共用实际控制逻辑，避免两条独立分支。参考 AdvantageKit6766 hood/flywheel。新增 FR-015 仿真边界短节（3 bullets + 闭环链 + 验收原则）；module-template/development Sim IO 段落指向共用边界；CTRE 手册 §5.2 加短检查项。证据：AdvantageKit6766 dbbac622 HoodIOSim/FlywheelIOSim extends 真实后端；官方 simulation-intro；26.70.0-alpha-2 TalonFXSimState.java；1678/2910/254 源码佐证。当前差异（DriveIOSim/PhysicsWorld 未经 Phoenix 仿真链、ElevatorIOSim mock、Mechanism.java.template 示意）只在 research/report 记录，规则不写豁免；运行源码和 template 代码保持现状 | 简单文档修正已授权直接实施（用户授权"目标清楚的简单文档/入口调整直接实施最后验收"）；implementation-complete / pending-coordinator-verification |
