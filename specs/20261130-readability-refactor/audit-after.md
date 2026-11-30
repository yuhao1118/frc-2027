# 可读性重构后审查

原五项输入边界与生命周期问题已修复，经独立终审核对实现及主 agent 的运行证据，未发现其中仍有未解项。本轮接续唯一独立可读性审查角色，不新增并行审查；生产 Java/Python 三目保持为零，不要求继续减少必要的安全或业务分支。

## 1. 统计结果

统计覆盖完整文件，新增的四个 Java 文件已计入。before 快照保持不动；最终 after 采样于 2026-11-30 13:58:05.389665 +08:00，包含五项修复。终审核对 91 文件的当前 SHA256 全部匹配，解析错误为零；不需要重采，数值未变化。当前目录没有 `.git`，本报告不是提交差异审查。

| 范围 | 文件 | try | catch | if | else | 三目 | 方法 | 长 | 复杂 | 并集 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 生产 Java | 67 | 25 | 17 | 330 | 13 | 0 | 496 | 0 | 7 | 7 |
| Python 工具/脚本 | 10 | 0 | 0 | 52 | 2 | 0 | 62 | 0 | 0 | 0 |
| 测试 | 14 | 21 | 0 | 21 | 2 | 1 | 96 | 4 | 2 | 4 |
| 合计 | 91 | 46 | 17 | 403 | 17 | 1 | 654 | 4 | 9 | 11 |

相比 before：三目 131→1，长或复杂方法 27→11，方法 459→654，if 314→403，物理行 8662→10868。三目展开、职责提取和显式校验都会增加行数或 if，不能把这些增量判为退步。

仅复用 `/tmp/frc_readability_audit_20261130.py` 的 `java_count` / `python_count`，未运行其 `main`。Java 使用原 tree-sitter 口径，Python 使用 ast；91 文件均无解析错误。[capture_after.py](capture_after.py) 可重新生成 after JSON/逐文件表，审查工具自身不在业务代码统计范围。

长方法为声明到结束 **>80 物理行**；复杂方法为复杂度代理 **≥15** 或分支嵌套 **≥4**；并集去重。try 含资源管理/finally，catch 含 Python except，else 含 else-if/elif 连接。代理不是标准圈复杂度，也不是缺陷数。

完整位置与 SHA256 见 [counts-after.json](counts-after.json)，逐文件表及方法候选见 [counts-after-by-file.md](counts-after-by-file.md)。生成目录内四个 Java 文件排除，手写生成器自身计入；构建产物和依赖不计入。

测试唯一三目在 `SeasonValidationTest.java:169-173`，为独立命名的 `WPILOGWriter writer` 初始化，不嵌入调用参数、返回值或 lambda，符合本次允许范围。

before 两份产物与 after 内保存的基线 SHA256 一致：`counts-before.json` 为 `f17d4c329fe524de94b3bb333992c0afc96801b35afef0044ff39cae82335450`，`audit-before.md` 为 `53427e36b17faeeb50382f1db7a13ebacbe052eb24db433168fae8f14f3ebd60`。after JSON 为 `57580d83b9ece17b63eded883dfacf3ee6e419687f73e114d2eaad6c3940e2ca`；`figure-sources.json` 的 before/after 来源均匹配，图中 131→1、27→11、13→17 与 JSON 一致。未改 counts、图或来源清单。

## 2. 可执行问题

以下五项原发现、处理建议及历史源码定位原文保留，描述的是修复前状态，不是当前未解问题。每项末尾的 resolution 给出当前行号和验证范围。P2 是原发现级别，未声称已发生实车故障，也不把历史问题冒充本次引入的回归。

### 2.1 加载异常职责

**P2，高置信度，可读性/诊断问题。** [TrajectoryRepository.java:23-64](file:///Users/yuhao1118/frc-workspace/frc-2027/src/main/java/frc/robot/commands/auto/TrajectoryRepository.java#L23-L64) 的 `catch(IOException | RuntimeException)` 覆盖读文件、JSON 解码、校验和/模型/schema 检查、Choreo 加载及内部 `validate`。内部主动抛出的约束错误被二次包装；意外 NPE/索引错误也变成 “Cannot load”，上层再将其视为外部轨迹拒绝。未来调整验证代码时难以区分坏资产与实现错误。

处理：按 `readAsset`、JSON/schema 解码、资产一致性、轨迹约束四个阶段提取命名方法。只在读取/解码方法捕获 IOException 及已确认的解析异常（如 Gson `JsonParseException`），附文件路径；校验主动抛出的 `IllegalArgumentException` 直接传播，内部 `validate` 放在这些 catch 之外。

不能只删 RuntimeException 捕获：当前 `getAsJsonObject/getAsString` 链遇到缺字段或错误类型还会抛 NPE、IllegalStateException 等。解码阶段应明确验证必要字段/类型，或仅在该局部边界转换这些已识别的 schema 失败，不为整个 load 保留任意 RuntimeException 兜底。RobotProfile/CameraFrame 的 Gson record 包装 catch 与此不同，仍应保留。

验证：缺文件、非法 JSON、缺字段/错误类型、checksum/model 不匹配、非法样本均安全拒绝且原因明确；内部编程异常不伪装成解析失败。所有有限值、时序、动力学、模块顺序和事件业务 if 原样保留。

**Resolution：已修复。** 当前 [load/read/decode:27-63](file:///Users/yuhao1118/frc-workspace/frc-2027/src/main/java/frc/robot/commands/auto/TrajectoryRepository.java#L27-L63) 分离读取与 JSON 解码；只在局部捕获 IOException / JsonParseException。[一致性及 schema:65-127](file:///Users/yuhao1118/frc-workspace/frc-2027/src/main/java/frc/robot/commands/auto/TrajectoryRepository.java#L65-L127) 显式检查字段类型；Choreo 加载与 [validate:129-177](file:///Users/yuhao1118/frc-workspace/frc-2027/src/main/java/frc/robot/commands/auto/TrajectoryRepository.java#L129-L177) 不在解析 catch 内，校验错误直接传播。

`ReadabilityBoundaryProbe.assetDecoding` 覆盖缺文件、非法 JSON、非对象、六种畸形 schema、checksum/model 不匹配；断言约束错误无二次 cause 包装，直接 `validate(null, ...)` 仍为 NPE。现有普通测试覆盖非法样本及缺文件，build 日志显示 PASS。probe 是局部边界反射检查，不宣称模拟了每一种 Choreo 内部错误；结合静态 catch 范围，原职责混淆已消除。

### 2.2 模块 seed 内容

**P2，高置信度。** [Drive.java:157-171](file:///Users/yuhao1118/frc-workspace/frc-2027/src/main/java/frc/robot/subsystems/drive/Drive.java#L157-L171) 已正确区分空数组与三元素等非法形状，probe 验证 0/3/4 首次 seed 均 PASS。但四元素内容未检查非空及速度/角度有限值；非法状态可直接成为 generator 的 previous。`Localization.update` 的有限底盘速度/位置批次检查不覆盖此数组。

处理：只在实际消费模块状态的 seed 边界验证每个元素，非法内容停止并记录原因。保持空数组兼容；长度检查放在 seed 时合理，后续用 generator previous 而不消费当前模块数组，不要求为了防御数量对每周期重复检查。

验证：首次 seed 四元素数组分别含 NaN 速度、null 元素、null/非有限角度；合法恢复及零元素兼容。检查无非法目标发布，不只检查数组长度。

**Resolution：已修复。** 当前 [seedGenerator:157-182](file:///Users/yuhao1118/frc-workspace/frc-2027/src/main/java/frc/robot/subsystems/drive/Drive.java#L157-L182) 在实际 seed 消费处检查元素、angle 和两类有限值；[runVelocity:135-146](file:///Users/yuhao1118/frc-workspace/frc-2027/src/main/java/frc/robot/subsystems/drive/Drive.java#L135-L146) 失败即停车返回，不调用 generator 或发布目标，成功后不重复检查未再消费的当前数组。

`ReadabilityBoundaryProbe.seedContents` 分别注入 NaN 速度、null 元素、null 角度、NaN 角度，每种均断言零目标发布及停车，并用合法四元素恢复到一次输出，日志 PASS。空数组/三元素/合法四元素兼容仍由原 `ReadabilityProbe` 的 PASS 证据覆盖；这次没有重复运行。

### 2.3 连续段重复推进

**P2，高置信度，before 已存在。** [AutoSequence.java:249-292](file:///Users/yuhao1118/frc-workspace/frc-2027/src/main/java/frc/robot/commands/auto/AutoSequence.java#L249-L292) 在段末先 `follower.accept`，再 `nativeCommand.end(false)`，连续段随后又 accept 下一段首样本。

已核对本机固定版本 `ChoreoLib-java-2027.0.0-alpha-3-sources.jar` 内 `AutoTrajectory.cmdEnd`：正常结束会调用最终样本 controller；本工程 factory 的 controller 正是 `follower::accept`。因此连续边界一个主周期可能推进 generator **三次**，SETTLE 边界两次；每次却都使用完整 `controlPeriod`。即使边界目标连续，也可能多推进加速度/转向约束状态。方法拆分和零三目未消除该语义风险。

处理：让回放适配层独占每周期的控制采样，保留 native initialize/end 与轨迹日志，但避免 native 正常结束回调再次输出；明确边界周期选择末样本还是下一段首样本，最多推进 generator 一次。不能直接删掉必要的 `end(false)`。

验证：在 CONTINUE、SETTLE 边界记录 `setModuleTargets` 调用次数及 generator 状态增量；仍须检查连续速度、事件一次、最终稳定到位及原生回放。

**Resolution：已修复。** 当前 [startRoutine:173-192](file:///Users/yuhao1118/frc-workspace/frc-2027/src/main/java/frc/robot/commands/auto/AutoSequence.java#L173-L192) 将 native controller 接到 `ignoreNativeSample`，保留 initialize/end 和轨迹日志；[tracking/段末/next:262-307](file:///Users/yuhao1118/frc-workspace/frc-2027/src/main/java/frc/robot/commands/auto/AutoSequence.java#L262-L307) 只输出本段采样，CONTINUE 本周期保留末样本，下一周期才输出下一段；SETTLE 初始化当周期不 execute。

`ReadabilityBoundaryProbe.boundaryOutputs` 对完整 continuous 运行逐周期断言 `setModuleTargets` 增量 ≤1，检查 CONTINUE 恰好一次且无 stop、可执行 vx >0.5、至少三个边界/阶段变化、事件一次及最终 SUCCESS，日志 PASS。它未直接读取 generator 私有状态增量；静态路径中每次发布仅对应一次 `generateSetpoint`，没有把未测的内部增量写成额外通过项。四组完整 Robot 回放及五组代表回放另有 PASS。

### 2.4 生命周期异常

**P2，高置信度，扩展入口风险。** [AutoSequence.java:212-267](file:///Users/yuhao1118/frc-workspace/frc-2027/src/main/java/frc/robot/commands/auto/AutoSequence.java#L212-L267) 只在启动阶段捕获生命周期异常。已绑定事件若抛 `RuntimeException`，异常发生前 follower 已发布运动目标，但本命令既不转 FAULT，也不执行停车或清理。

当前生产选项传入空事件表，不能写成当前路线已经触发；构造器明确开放事件回调，新增机构事件时就会接触该边界。另见 [end:325-342](file:///Users/yuhao1118/frc-workspace/frc-2027/src/main/java/frc/robot/commands/auto/AutoSequence.java#L325-L342)：子命令结束若抛异常，后续资源释放与最后停车也会被跳过。

处理：定义一个执行期失败入口，记录事件/阶段原因，停车并结束已启动资源；清理使用独立的 finally/异常汇总，确保某个资源结束失败仍尝试其余释放。保留原异常或独立内部失败日志，不把异常伪装成非法轨迹；清理后置空引用，避免重复 end。

验证：事件回调抛错、启动部分完成后失败、子命令 end 抛错、取消与重复运行。检查 FAULT、停车尝试、每个已启动资源恰好一次释放及后续可运行。

**Resolution：已修复。** 当前 [execute:217-227](file:///Users/yuhao1118/frc-workspace/frc-2027/src/main/java/frc/robot/commands/auto/AutoSequence.java#L217-L227) 将执行期 RuntimeException 交给失败入口；[所有权与清理:337-409](file:///Users/yuhao1118/frc-workspace/frc-2027/src/main/java/frc/robot/commands/auto/AutoSequence.java#L337-L409) 在 initialize 前登记，在正常 end 前移除。清理先清空列表及引用，再按 `releasing.reversed()` LIFO 逐个尝试 end；每个失败独立汇总，finally 尝试停车。原异常与 suppressed 清理异常保留在 `Auto/Failure`，取消不覆盖 FAULT。

`ReadabilityBoundaryProbe.failedLifecycle` 注入事件失败及中间资源 release failure，检查 FAULT/停车、原 cause 身份及一个 suppressed、三个资源各结束一次、列表与引用清空；重复 end 不重放释放，下一次 initialize 能恢复。启动 clock 在 routine 已启动后抛错，也检查资源清空和停车，日志 PASS。LIFO 顺序由源码独立核对；probe 断言释放次数与不中断清理，未记录顺序，也未直接让生产 native/settle 的 end 抛错。不将这些未单独注入的组合写成已实测，但共用清理路径的原跳过释放风险已修复。

### 2.5 空 profile 解析

**P2，高置信度，错误契约不一致。** [RobotProfile.java:260-266](file:///Users/yuhao1118/frc-workspace/frc-2027/src/main/java/frc/robot/config/RobotProfile.java#L260-L266) 直接返回 Gson 结果。JSON `null` 或空输入可以得到 null，不经过 record 构造校验；`RuntimeIdentity.replay` 随后在 `Optional.of` 抛 NPE，丢失入口约定的 “Invalid saved profile” 分类。它不会创建硬件，但错误落在了错误的职责层。

处理：像 `CameraFrame.fromJson` 一样，在解析调用之外拒绝 null，仍抛含上下文的 `IllegalArgumentException`。增加 null/空 JSON、缺字段、非法 record 参数和正常回放恢复的用例。

**Resolution：已修复。** 当前 [fromJson:260-272](file:///Users/yuhao1118/frc-workspace/frc-2027/src/main/java/frc/robot/config/RobotProfile.java#L260-L272) 在 Gson 调用之外拒绝 null，仍归类为 `Invalid saved profile`；局部 Gson catch 保留 record 构造拒绝的上下文，不扩展到后续使用。

`ReadabilityBoundaryProbe.profileJson` 对 `"null"`、空字符串、`{}` 和只有非法 id 的对象检查该错误分类，对正常 profile 检查往返相等，日志 PASS。四组完整原生回放另验证正常日志身份恢复；原 `Optional.of` 才暴露空 profile 的错误契约问题已消除。

## 3. 职责与保留项

职责已经比 before 更容易找到。四个新增类型各有实际使用者，没有为自然业务 if 建立多层状态类。

| 变化点 | 静态复查结论 |
| --- | --- |
| 自动选择 | `AutoDefinition` 表集中选项与工厂；每次产生新命令；`SelectedAuto` 让灯效不再发现具体自动类 |
| 自动阶段 | `Phase` 与 prepare/start/tracking/settling/event 方法分工明确；暂停只影响 tracking，SETTLE 保留独立停车期限；native 只管生命周期/日志，回放时钟独占输出；原异常和重复输出问题已修复 |
| 自动资源 | `ownedCommands` 在 initialize 前取得所有权，正常 end 前移除，失败按 LIFO 释放；单个 end 失败不跳过其余资源或 finally 停车；清理错误保留为 suppressed |
| 灯效 | `sampleTasks` 每次 render 对激活候选 effect/progress 各取一次，所有分区共享快照；null 仅在采样入口表示未激活；同级来源排序、租期和模式释放保留 |
| winner 查询 | 明确查询当前任务，复用仲裁规则；查询会另取一次快照，不是上次 render 的结果。这是已写明的接口语义，不当作 render 重复求值 |
| profile / 电机 | `Dimensions` 集中两台差异，硬件布局命名分块；`MotorModels` 被控制/物理/导出共用；未虚构队号，未 commissioning 的 REAL 门禁保留 |
| 日志分析 | `AnalysisAccumulator` 分类别聚合；解析 catch 不再包统计/CSV；`PoseErrors` 用 presence 表示缺真值/目标，CSV 不再把缺测误差伪作零 |
| Gson catch | CameraFrame / RobotProfile 的 RuntimeException catch 仅包 Gson 调用。record 适配器可包装构造拒绝，不能只凭 catch 类型宽就要求删除；后续统计/控制不在其中 |
| Python 校验 | 10 个工具/脚本 AST 中 assert 均为 0，完整性和验收改用显式 if/raise；最终 `verify_full_robot` 用 `not(实际值 < 门槛且状态合法)`，NaN 不会通过；`check=True` 保留，`-O` 不删除显式检查 |

剩余七个生产复杂方法主要为 profile、轨迹、相机校验及耦合拟合。它们有明确的数据边界，guard chain 不等于职责混乱；本轮不提出为了降代理值继续拆分的要求。

必须保留：未知身份/未标定硬件门禁，记录后再定位的固定周期，数组/有限值/时间校验，禁用与断连停车，视觉质量和融合历史两层边界，CONTINUE/SETTLE 的自然业务选择，稳定到位/接管/超时，灯效分区/租期/重连，资源管理 try/finally。

## 4. 验证边界

本 agent 只终审原五项、核对统计 SHA 和读取既有运行证据；只修改 `audit-after.md` 与 `document-review-round2.md`。没有修改生产/测试/两份主报告，没有运行原统计脚本 main、重采统计或重复测试，没有调用其他 CR 技能、独立并行 agent、审批、Lark、部署、真实电压、提交或推送。

主 agent 已完成且本次读取修复后日志显示 PASS：build 与 45 项普通测试、validateSeason 300 次；四组完整生产 Robot SIM 及各自 REPLAY；五组代表性回放/两组分析；SystemCore 62 个 AArch64 原生库。`validation/summary.json` 确认每组 SIM 3000 周期、排除 200 后测量 2800，REPLAY 各比较 3001；P99 为 0.529167–0.74425 ms，决策差异 0、最大位姿差约 1.39e-17 m、速度差 0。本 agent 未进行实车验收。

本轮完整读取 `/tmp/frc6766-plan-20261130/ReadabilityBoundaryProbe.java` 及 `readability-boundary-probe.log`，新增覆盖及未单独覆盖的边界见各项 resolution。前次 `ReadabilityProbe` 的 supplier/数组形状/CSV 缺值证据作为历史验证保留，不冒充新 probe 覆盖。

本轮日志来源：`/tmp/frc6766-plan-20261130/readability-fixes-{build-batch,full-robot,native-replays,systemcore-verify,python-probe}.log`。Python probe 显示超限 P99、队列故障、回放决策差异/位姿差及两种 NaN 均被门槛拒绝。build 日志仍有依赖的 Unsafe 弃用警告，不等于构建失败；运行 PASS 不等于实车或 Windows/Linux 已验证。

独立终审结论：原五项均已修复，限定范围内无新实质代码问题；没有扩大审查到其他代码。两份报告的陌生读者终审单独记录在 [document-review-round2.md](document-review-round2.md)，不借源码或本节运行日志替文档补上下文。统计候选、静态实现、普通测试、闭环仿真、原生回放及实车边界分别陈述，未用语法数量充当功能通过证明。
