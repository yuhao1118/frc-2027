# 实施任务

Revision：r10（简单文档修正，用户授权"目标清楚的简单文档/入口调整直接实施最后验收"）。r9 完成手册选择原则与 Java 骨架 EnableFOC 示范修正。r10 子系统 AGENTS 加仿真边界短节 + module-template/development/手册 §5.2 入口同步；旧 r5-r9 历史结果保留，本轮检查待协调者完成。

## 阶段 1 · 写手册正文（FR-001/FR-002/FR-003/FR-005/FR-006/FR-007/FR-008）

- [x] §1 适用与选型：版本与证据入口（vendordeps 26.70.0-alpha-2 + 版本化 Maven 路径 + 本地 jar 路径 + 官方文档清单注明 stable 可能陈旧 + 参考项目 26.2.0 区分 + changelog）；控制模式四维；项目默认选择与例外（plan §1.5，r5 已批准）。区分官方约束/项目建议/条件/未实车，不强制每节齐四标签。补"worktree Falcon500 是未测量示例占位，6766 实际行走电机 Kraken X60"。
- [x] §2 配置与单位：`getConfigurator().apply` 阻塞 IO、装配期完整 apply、受控点只更新相关组+检查 StatusCode、不周期 apply/refresh/optimize 配置（指 `Configurator` 操作，不禁止 `StatusSignal.refresh`/`refreshAll` 周期输入刷新）、不新建后台配置线程/重试框架；电流限制（Stator 控扭矩/加速、Supply 控电池取电、TorqueCurrent 峰值与 Stator 共同生效，厂商默认数字非通用安全值）；反馈物理转数比率与 SI 换算分开。
- [x] §3 CAN 与采样：信号依赖与发布频率（getXXX/refreshAll/waitForAll 语义、setUpdateFrequency 同帧取最高看 getAppliedUpdateFrequency、optimizeBusUtilization(4.0) 默认、**条件式操作顺序**——列依赖/诊断清单→显式设所需频率→核实实际频率/总线与数据时效→有负载/时效证据或明确负载预算收益才 optimize→使用后复核；默认保留厂商普通诊断发布，只有需要时按用途设频，不得"仅按主机读不读"关闭信号，也不为节约默认关全部未用信号；必要依赖即使主控不读也须持续发布；高频诊断/SysId 需显式保留；现有 native Swerve 的 optimize 不改 Java 也不判错误；SystemCore 简短实际结论看各总线利用率/帧率/丢帧/信号时效，不写百科）；Follower 依赖信号（跟输出不跟目标、leader 信号靠设备持续发布团队显式设频 ≥20Hz 底线、三种切换三种都设频、refreshAll 只刷新缓存不能替代设备发布、TorqueCurrent≠StatorCurrent）；Remote/Fused/Sync（同总线、融合准备期、授权缺失厂商退 remote 不设计 fallback）；feeder 未显式 DutyCycle 反例跟 Follower 规则；DAQ getter 正确约定（默认 refresh 触发缓存刷新、getXXX(false) 仅在已刷新前提下复制，列 research 后续修复任务）。
- [x] §4 控制请求与同步：实例按 IO 拥有者复用、不跨线程共享可变请求、withX 修改自身、不每周期 new；UpdateFreqHz 语义、0 是一发 ≤50ms、常驻请求保留周期发送、native withUpdatePeriod(0)≠motor UpdateFreqHz=0；timesync 与授权（UseTimesync 前提 Pro+CANivore+ControlTimesyncFreqHz 非 0+UpdateFreqHz=0；两版本默认 0 使 UseTimesync 无效——参考项目真实反例；SystemCore 全总线 waitForAll/refreshAll 官方明确，UseTimesync/DynamicMM 硬件前提未确认是 research 缺口，不默认启用不否认能力；FOC 与 MM 见 §1.2/§1.3，§4.4 删除重复）。
- [x] §5 工程接入与检查：记录位置（Full/Lite 任务写 plan 或 spec "技术方案"，Fast path 交付简述适用规则/改动/验证，不因手册新增单独 spec 门槛；不塞 IO 类头/Config 注释，不新增通用模板/注册表）；合规检查项（跟对应规则不独立成百科）。
- [x] 代码骨架：§3/§4 含 Java25/Phoenix 26.70.0-alpha-2 骨架（plan §1.8 r5 方案），独立 Java 类/方法接收已授权 TalonFX，`getConfigurator().apply`、`VoltageOut.withOutput`，**`initialize` 不无条件 optimize，拆出可选 `optimizeUnusedSignals()` 单独给条件**，含 follower 三种依赖发布及控制请求复用、`refreshAll`、`getAppliedUpdateFrequency`，不实例化真实设备，无 main，中文文件说明/顶层 import/无三目/清晰分块，不新增"项目默认布尔开关"架构。

## 阶段 2 · 规范路由文件写入 + 人类索引加链接（FR-004/FR-009，见 plan §1.9/§1.10）

**规范路由文件（修改规范段落，不只加链接）**：

- [x] `AGENTS.md`（根）第 6 节任务表加条件式必读行（plan §1.10 根规则）：**根入口定义完整规则**——任务触发证据（语义+代码，含 CAN 信号设频/optimize）、必读时点（方案设计前/实施范围变更即读）、首次读完整手册应用时重点查对应章节、`--bare` bootstrap 要求、委派子 Agent prompt 含 worktree 绝对路径+手册路径+先读、缺文件暂停（路径错误可恢复 vs 真正不可读两分支）；**CAN 信号操作条件式**（不强制所有普通 CTRE 电机 optimize，按手册第 3 章条件式顺序）。
- [x] `docs/AGENTS.md` guidance 表加手册行；"新会话核对"补条件说明：`--bare`/非自动加载工具须 bootstrap 显式 Read 根 AGENTS，CTRE 任务另含手册准确路径。
- [x] `docs/guidance/development.md` 主流程表后加条件段：涉及 CTRE 运动设备（触发证据见 plan §1.10）在方案设计前首次 Read 完整手册，应用时重点查对应章节。
- [x] `docs/reference/module-template.md` 接入步骤表第 1 行加引用与必读时点：定义 IO 时若拟用 CTRE 电机先读手册。
- [x] `src/main/java/frc/robot/subsystems/drive/AGENTS.md` "相关"加链接+条件行：改 native Swerve 信号/请求边界前 Read 手册（首次完整，应用时重点查对应章节）。
- [x] `.agents/skills/frc-debug/SKILL.md` "先读"加条件行：涉及 CTRE 设备/信号/请求诊断时先 Read 手册再提假设。

**以上 5 个非根路由文件在自身职责范围内显式触发并引用根规则，不各自复制完整四要素规范。**

**人类索引文件（仅加导航链接不改正文）**：

- [x] `docs/ctre-integration.md` 末尾"相关指南"加链接。
- [x] `README.md` 第 5 节开发导航加链接。

**验证**：

- [x] 确认 `CLAUDE.md` 仍只有 `@AGENTS.md`，不复制正文（不改）。

## 阶段 3 · 验证（FR-002/FR-009/FR-010，见 test-plan）

- [x] 阅读检查：5 章齐全（`rg '^## '`）、每章一句目的、证据路径、记录位置、合规清单、timesync 前提、DAQ getter 约定、反例跟规则。
- [x] `rg` 检查：链接路径、章节标题、API 符号（getConfigurator/apply、withOutput）。
- [x] API 编译检查：提取文档实际 Java 块到项目外临时目录 `/tmp/ctre-guide-example-check/`，用 `javac --release 25 -proc:none` + 项目实际 resolved compileClasspath（临时 Gradle init script 注册任务打印 `sourceSets.main.compileClasspath`，`-q` 抑制日志）编译，保存完整编译日志，退出 0；完全不运行硬件。
- [x] jar 内符号核对：骨架引用的类/方法在 sources jar 内存在。
- [x] FR-009 规范路由文件检查：根 AGENTS 含完整四要素；其余 5 个路由文件在自身职责范围内显式触发并引用根规则，整体覆盖四要素；与 plan §1.10 步骤表与根规则对照。
- [x] FR-010 行为验收：按 test-plan §4 场景 A-E2 用独立只读 Agent 测真实平台文件读取，核对指向当前任务 worktree 预期手册绝对路径并成功返回完整正文。初轮 E2 真实拒绝后仍给通用 IO 框架不通过，修根暂停规则后最终 E2 真实拒绝并只报告缺口暂停通过；详见 [report.md](report.md)。
- [x] 不新增持久 verify 脚本/无意义单测、不启动 SIM 假装证明 CAN。临时日志/脚本放项目外。

## 阶段 4 · 交付

- [x] 核对最终 diff 对应 FR-001..FR-010。
- [x] 区分文档/导航检查通过项与未实车 CAN/FOC/固件/负载、未 Win/Linux 行为项。
- [x] 验收通过后创建 `report.md`，交用户 review。
- [x] 不提交、不合并、不部署、不操纵硬件（持续保持）。

## r5 实施后补丁（不改目标/范围/关键方案，不新增审批）

本轮补丁只改根 AGENTS 新增规则段、drive/AGENTS 已有新增行和手册呈现段；spec/plan/tasks/test-plan 同步 E2 失败分支语义澄清。补丁项已落地，文档验收完成。

- [x] 根 AGENTS 第 6 节 CTRE 规则拆为短条目，补六个缺口：触发证据（代码+反例）、必读时点（实施范围变更即读/worktree 切换重读）、委派（明确任务+根规则读取+上下文交接）、应用留痕（Full/Lite 记录/Fast 简述）、验收（真实读取核对）、缺文件两分支（另一 worktree 不替代/暂停不给硬件方案或通用 IO 框架作替代）。
- [x] drive/AGENTS "相关"行改为显式链接根 AGENTS 第 6 节权威完整规则，不复制全文。
- [x] 手册五章首段只留一句目的，删"读完应能"和目录复述。
- [x] 名词表按模块分组，首列同组后续留空；§3.7 步骤表同理。
- [x] §3.7 说明列压缩重复规则，保留谁做什么/输入输出/失败，完整类用方法关联。
- [x] §3.7 API 注意拆为短 bullet。
- [x] §5.2 检查清单每项压为能判定是否已做+章节指针，不复述规则全文。
- [x] §3.6 删除 SystemCore 规格截图占位（P16/T5 接受无图：实际项目总线/控制行为未运行，不用规格图片冒充实际行为；纯 API 使用步骤以编译与源码证据为准）。
- [x] spec §3.1 step6/FR-010、plan §1.10 步骤表/拟议原文、test-plan §4 E2 场景与验收判定同步 E2 澄清：暂停期间不给该 CTRE 任务的硬件方案/API 建议/Config 字段/所谓通用 IO 框架作替代，只可继续独立无关任务。

## 阶段 5 · r6 新增：ctre-integration 迁移与条件式命中（FR-011/FR-012）

获批后按 [plan §1.11](plan.md) 步骤表与逐文件改动执行。共同权限/失败处理引用 [plan §1.10](plan.md)。

- [x] 核 main 当前 `docs/ctre-integration.md` 正文 diff（e57e574 仅调研快照），确认三事实（①CombatA commissioned=true ②生成结构不手改、标定增益/极速可人工二次标定、重生成覆盖后 review 核对/恢复 ③driveGains/steerGains 来自 TunerConstants、native SwerveModule 应用、不追加第二套 apply）；生成脚本一次生成 A/B 两份，重生成核对两台车人工标定值；本 worktree 旧副本三事实处过时不覆盖 main。
- [x] FR-011 迁移：`docs/ctre-integration.md` → `docs/guidance/ctre-integration.md`，完整迁移四章，删旧路径文件（不留副本/软链），相对链接改同目录 + `../reference/coordinates-config.md`。
- [x] FR-011 入口同步新路径：根 AGENTS 第 6 节、docs/AGENTS guidance 表/两文职责索引、development、drive/AGENTS 生成/装配段、README 生成段、workspace-setup 使用 corvus 生成段、calibration 参数回写段、手册互链；frc-debug 只按职责引用根选择，现有引用足够就不重复改；module-template/CLAUDE 仅核对不改。
- [x] FR-011 验收（静态迁移）：迁移唯一（旧路径消失）/所有活跃链接指向新路径/三事实保留/源正文只允许迁移链接与互链变化/手册 Java 块逐字未变/未变 Java 块只比较已编译源。证据 `/tmp/ctre-guide-r6-static-audit.json`，静态 14 项通过。test-plan 静态迁移检查通过。
- [x] FR-012 根 AGENTS 第 6 节新增选择规则短条（plan §1.11 拟议原文，含参数归属：DriveConfig 轮径/传动/耦合/位置读取生成物；CombatA maxModuleVelocity=5.12 独立手填、B 才读 SpeedAt12Volts、maxVelocity=4.0 独立驾驶限制；native 装配含 DriveIOPhoenix 共享后端构造链/参数覆盖）；反例（普通 TalonFX 升降/滚筒只读电机手册；纯轨迹/PhotonVision/CANdle/仅改路线点不读；普通驾驶手感/驾驶限速调参本身不因此强制读）；正例边界（修改轮组极速/其来源；仅改整车质量/惯量/电机模型/摩擦或 Choreo 物理模型；新增机构同步整车质量/惯量）；缺文件处理见 plan §1.10。
- [~] FR-012 行为验收：test-plan §4 场景 F/G/G2/H/I 用独立只读 CLI Read/Glob/Grep，实际完整正文在建议前，日志/tmp；根规则改变后原 A-E2 复测。G（DriveConfig 轮径/传动）属底盘生成/装配类，要求子系统 AGENTS+接入指南+电机手册三份完整 Read；G2 只改整车物理模型（不含 CTRE 关键词）正例，只读接入指南，仍归 G 组。r7 实测十一例九项结构检查通过，B/G 失败；整体行为验收未通过，独立语义复核未执行（`/tmp/ctre-guide-r7-latest-reader-audit.json`）。r8 重组通用规则后已复测（14 例，结构 10/14 通过、语义 9/14 通过，整体未通过）。
- [ ] r6/r7/r8 行为验收全量通过后，在 report.md 记录通过并交付。r7 已执行静态（26 项通过）和十一例行为（九项结构检查通过，B/G 失败，整体未通过）；r8 已执行 14 例行为验收（结构 10/14 通过、语义 9/14 通过，整体未通过），最终用户验收待进行。

## 阶段 6 · r6 入口一致性修正（已批准规则，不改目标/范围/关键方案）

r6 真实验收发现本 worktree 旧分支根 AGENTS"生成文件禁止手改"措辞误导真实 F 会话，认为生成后不能手调增益。此处沿用主工作区已存在的同一规则做入口一致性修复，不改 r6 已批准的方案/范围/验收。指南正文与手册正文保持本轮批准内容。

- [x] 根 AGENTS 第 2 节"生成资产"行同步主工作区标定例外（官方生成结构不手改，TunerConstants 标定参数允许人工二次标定，再生成会覆盖，需 review 恢复）。
- [x] 根 AGENTS 第 5 节"生成文件不手改"行同步主工作区同条标定例外（改标题为"生成结构不手改，标定值可手调"，补 TunerConstants 标定参数人工二次标定 / 重生成 review 恢复）。
- [x] 根 AGENTS 第 6 节参数归属行改为按任务核对 A/B 实际参数入口：轮径/传动/耦合/位置读取生成物；轮组极速来源在对应 A/B 工厂与生成常量核对，与独立驾驶限速分开；不把 main 的 5.12 写成本 f927585 worktree 源码值（当前数字在 research §8.2 明确属于 main 调研快照）；普通驾驶手感/驾驶限速调参不因此强制读接入指南的规则保留。
- [x] README 生成段"修改输入后…不手改生成 Java"改为结构/标定区分（官方生成结构不手改 / TunerConstants 标定参数允许人工二次标定 / 重生成 review 恢复）；段末只用"接入流程见 [CTRE 底盘接入](...)"导航，不再写"任务先读"触发句。
- [x] `docs/guidance/calibration.md` 第 3 节参数回写段开头按主工作区同段区分：标准输入支持的身份/几何写回输入；增益/实测极速等 TunerConstants 标定值生成后可人工更新、重生成 review 恢复。其余旧分支正文与新入口保留。
- [x] spec/plan/tasks 记录本次已批准规则的一致性修正；report 最终由协调者给验收事实再收尾。

## 阶段 7 · r7 新增：CTRE 选文规则迁移到子系统 AGENTS（FR-013）

获批后按 [plan §1.12](plan.md) 迁移流程与逐文件改动执行。选文规则内容沿用 [plan §1.10/§1.11](plan.md)，只迁移位置与入口引用。

- [x] 新建 `src/main/java/frc/robot/subsystems/AGENTS.md`：把根 AGENTS 第 6 节完整 CTRE 选文规则迁移到此（三类选文/参数归属/触发证据/共用生命周期/CAN 条件式/bootstrap），引用电机手册与接入指南路径。
- [x] 根 AGENTS 第 6 节改为短导航：完整规则移出，只留"涉及 CTRE 设备/底盘生成与装配/轮组参数与标定/整车物理模型同步，先读子系统 AGENTS"；任务表 CTRE 行改引用子系统 AGENTS。
- [x] 全部活跃引用同步指向子系统 AGENTS：docs/AGENTS bootstrap、development、drive/AGENTS"相关"行、module-template、frc-debug、workspace-setup、calibration、电机手册互链。
- [x] 委派 prompt 更新：父 prompt 含 worktree+根 AGENTS+子系统 AGENTS+必读文档准确绝对路径与先读要求；`--bare` 先读根短入口再完整读子系统规则。
- [x] FR-013 静态验收：完整规则只存在子系统 AGENTS 一处；根第 6 节为短导航不含完整规则；全部活跃引用准确；三类选文一致；接入指南迁移正文与 Java 骨架逐字未变。无需重复编译未变骨架。实测 26 项静态通过，证据 `/tmp/ctre-guide-r7-static-audit.json`。
- [~] FR-013 行为验收：test-plan §4 场景 A/B/C/D/E1/E2/F/G/G2/H/I 在 r7 实现后执行；Read 时序为根→子系统 AGENTS→所需文档→技术建议。实测十一例九项结构检查通过，B/G 失败（`/tmp/ctre-guide-r7-latest-reader-audit.json`），整体行为验收未通过，独立语义复核未执行。r8 重组通用规则后已复测（14 例，结构 10/14 通过、语义 9/14 通过，整体未通过）。
- [ ] r7 行为验收全量通过后，在 report.md 记录通过并交付。r8 已复测但整体未通过，最终用户验收待进行。

## 阶段 8 · r8 新增：子系统 AGENTS 重写为通用开发规则（FR-014）

按 [plan §1.13](plan.md) 重写流程与逐文件改动执行。用户纠正：子系统 AGENTS 应主要讲 subsystem 架构，CTRE 降为设备要求一节；删重复防御性表述。用户授权"简单文档/入口调整直接实施最后验收"，实施项按实际勾选，行为验收已由协调者实际执行，结果见下。

- [x] 重写 `src/main/java/frc/robot/subsystems/AGENTS.md`：按 plan §1.13 拟议全文重写为"子系统开发规则"（四节+CTRE 设备节+模块导航）；目录与职责含文件布局与 IO 实现选择；周期与运行模式含运动命令 end/interrupt 停止输出+释放灯效句柄、灯效联盟色/健康跨禁用持续；CTRE 三类选文保留；删 r7 重复的防御性表述（共用生命周期/缺文件处理/CAN 条件式/bootstrap 四节合并为一段）。
- [x] 根 AGENTS 第 6 节现有"新机构"行改为"新增/修改 subsystem"，先读列加入子系统 AGENTS（共用规则）+ 模块模板（详例）两个入口；CTRE 行措辞改为"按设备文档规则选文"。根 AGENTS §0 补"简单文档/入口调整直接实施"Fast path 说明。
- [x] 全部活跃入口按 plan §1.13 入口改动表更新：docs/AGENTS（通用 subsystem bootstrap）、development（新机构先读子系统 AGENTS）、module-template（引用共用开发规则）、drive/AGENTS（引用共用规则）、frc-debug（subsystem 诊断先读子系统 AGENTS）、workspace-setup（保留 corvus 生成段触发语境）、calibration（保留参数回写段触发语境）、手册互链。spec-driven-development.md §3 补 Fast path 说明。
- [x] FR-014 静态验收：子系统 AGENTS 标题与结构为通用开发规则（架构在前、CTRE 为设备一节）；根第 6 节"新机构"行改为"新增/修改 subsystem"含两个入口；入口从 CTRE 专用改为通用 subsystem；手册正文与 Java 骨架逐字未变。实测 35 项静态全通过、148 条链接存在（`/tmp/ctre-guide-r8-static-audit.json`）；43 项 G/P/T 逐项判定无遗漏（`/tmp/ctre-guide-r8-independent-review.md`、`/tmp/ctre-guide-r8-first-review.md`）。
- [ ] FR-014 行为验收：十一例复测（A/B/C/D/E1/E2/F/G/G2/H/I）+ 非 CTRE 架构正例（J 普通升降、K 视觉任务）+ 读文负例（L 普通机构不强制读电机手册）。14 例已执行（`/tmp/ctre-guide-r8-reader-audit.json`），结构 10/14 通过（B/G/K/L 漏读），语义 9/14 通过（B/G/H/K/L 失败），整体未通过。B/G 已有清楚规则仍被模型跳过；H 读齐文档但建议含 `VelocityVelocity` 类型名错误与 `RotorToSensorRatio` 字段误用（已从 pinned 源码确认）；K 提出旧日志兼容性越界（用户偏好一次改到位）。源文档无明确歧义需修正。不靠加重规则措辞或给普通 case 追加手册提示来变相通过。
- [x] 记录实际验收结果并交付本轮文档
- [ ] FR-014 行为验收全量通过（本轮 5 例失败），最终用户验收待进行

## 阶段 9 · r9 新增：手册选择原则与 Java 骨架 EnableFOC 示范修正（简单文档修正，已授权直接实施）

用户需求：默认团队有 Pro 授权，能用好的控制就用好的控制；开环按用途/重要性选择（indexer 用 duty cycle，intake 滚筒用电压）；泛化原则简单描述。最小调整手册，同步 spec/plan/tasks/test-plan/report。实现源代码、依赖和硬件配置不属于本轮范围。

- [x] 手册开头："非 Pro 新机构默认选 Voltage 系"改为"团队默认持有 Pro 授权，设备支持时先用能力更强的控制；按机构用途选目标与输出（见 §1.3）"
- [x] 手册 §1.2 Voltage vs DutyCycle：补 DutyCycle 掉压跟着降、Voltage 尝试维持请求电压、两者自身不是功率/电流限额（实际预算由 Supply 限流）、Voltage 不保证电流或吸力恒定
- [x] 手册 §1.3：一句原则（Pro 默认 + 按用途/重要性）加紧凑机构选择表（indexer/intake 滚筒/电梯翻折升降摆臂/shooter 飞轮/直接控扭矩）；FOC 团队标准改为默认 Pro + 设备支持显式 true；worktree proLicensed=false 保留快照事实但不据此决定新机构默认授权
- [x] 手册 §3.7 Java 骨架：`VoltageOut` 示范改 `withEnableFOC(true)` 并简化注释；其他 Java 逻辑保留
- [x] 同步 spec/plan/tasks/test-plan/report 当前选择原则与 r9 简短变更记录；旧 r5-r8 历史结果保留
- [x] 协调者完成 r9 定向检查、57 条实际链接检查、推荐 API 核对、Java 示例编译及独立第二轮复核；证据见 report 顶部。r8 行为验收失败记录保留。
- [ ] r9 最终用户验收

## 阶段 10 · r10 新增：子系统 AGENTS 仿真边界短节 + 入口同步（简单文档修正，已授权直接实施）

用户需求：子系统 AGENTS 明确 Sim IO 只负责模拟机构，CTRE 电机/控制器行为用 CTRE 官方 sim；REAL/SIM 共用实际控制逻辑，避免两条独立分支。参考 AdvantageKit6766 hood/flywheel。按 [plan §1.15](plan.md) 改动清单执行。

- [x] `src/main/java/frc/robot/subsystems/AGENTS.md` 加"仿真边界"短节（3 bullets + 闭环链 + 验收原则），位于"周期与运行模式"与"设备相关文档"之间
- [x] `docs/reference/module-template.md` 模板示例段补一句：模板内简单 Sim 是输入输出示意，不能复制为 CTRE 控制验收实现；指向子系统 AGENTS 仿真边界节
- [x] `docs/guidance/development.md` Sim IO 实现与仿真验收节末补一段指向子系统 AGENTS 仿真边界节
- [x] `docs/guidance/ctre-motor-best-practices.md` §5.2 检查清单加一个短条目链接子系统 AGENTS 仿真边界节
- [x] 同步 spec/plan/tasks/test-plan/report/research r10 范围、证据与验收计划；旧 r5-r9 历史保留
- [x] 手册仅补 §5.2 检查项，其余正文与 Java 骨架保持原样；接入指南、依赖、生成输入、运行源码和 template 代码未改
- [x] r10 协调者完成 18 项定向检查、90 条实际链接检查及独立第二轮复核；结果见 report 顶部
- [ ] r10 最终用户验收
