# 可读性重构前审查

本轮重构应优先消除重复读取、字符串分派和隐式状态，再按职责拆分长方法；不能以减少分支数为目标删掉安全校验。
自动、灯效和工具侧已有明确变化点，适合小型工厂、数据描述和显式状态；自然业务判定保留普通 `if`。

## 1. 范围与口径

这是用户指定的全文件、只读审查，不是提交差异审查。当前目录没有 `.git`，没有可用的 HEAD/提交身份。审查覆盖 63 个手写生产 Java 文件、10 个 Python 工具/脚本、14 个 Java 测试文件，共 87 个文件、8662 物理行。

排除 `src/main/java/**/generated/**` 的 4 个 Java 文件，以及 vendor、构建产物、生成资产、依赖源码。生成器本身是手写代码，因此 `scripts/generate_swerve.py` 和 `tools/generate_trajectories.py` 在范围内。没有发现范围内其他语言的脚本或测试。`Main.java` 是当前维护的启动源文件，虽有 WPILib 模板版权头，仍计入；第三方依赖不计入。

逐文件数字、所有语法位置、所有方法位置和源码 SHA256 位于 [counts-before.json](counts-before.json)。源码快照位于 `/tmp/frc-readability-snapshot-20261130/`，统计脚本位于 `/tmp/frc_readability_audit_20261130.py`，依赖只安装到 `/tmp/frc-readability-parser-20261130/`。本报告的行号以该快照为准，不覆盖主 agent 后续格式或源码变化。

统计方法：

- Java 使用 `tree-sitter 0.23.2` / `tree-sitter-java 0.23.5` 的语法树；Python 使用本机 Python 3.9 `ast`。全部 87 文件解析成功，无语法错误节点。
- `try` 计所有 try 语句，包括资源管理和仅带 finally 的 try；`catch` 按 catch 子句计，多异常联合 catch 仍为 1。Python `except` 对应 catch，本轮脚本为 0。
- `if` 按 if 节点计，Java `else if` 与 Python `elif` 各再计一个 if。`else` 计 if 的替代路径，包含 else-if/elif 连接；不计 Python 循环/try 的 else。分支不因单行、换行或有无大括号改变数量。
- 三目只计 Java `ternary_expression` 和 Python `IfExp`；不计 Java 泛型通配符、注释、字符串。生成器字符串中嵌入的 Java 不二次计数。
- 方法计有函数体的方法、显式构造器和 record 紧凑构造器；包含私有空构造器。接口无函数体声明、lambda 和字段初始化器不独立计为方法。Python 包含嵌套函数；不含 lambda。
- 长方法：声明起始行到结束行的物理行数 **>80**，含注解、签名、空行和注释。复杂方法：复杂度代理 **≥15** 或控制分支嵌套 **≥4**。两者并集去重。
- 复杂度代理从 1 开始，Java 对 if、循环、catch、三目、非 default switch 标签、`&&`/`||` 各加 1；Python 对 if/条件表达式/循环/except 加 1，BoolOp 每个连接加 1，推导式每个迭代器及过滤条件加 1。方法内 lambda/推导式算进所属方法，嵌套声明的方法体不重复算进外层。

局限：代理不是标准 CFG 圈复杂度，也不是认知复杂度；多标签 switch、短路链、lambda 和语法嵌套会影响数值。长方法会被日志字段和格式化拉长，短 guard chain 也可能被判为复杂。方法外的 Python 顶层 if 只进入文件数量，不进入方法复杂度。

`locations.ternary[].contexts` 通过祖先节点标记 argument/return/lambda，是定位候选，不是精确的数据流分析。生产 Java 有 47 个 argument 候选、22 个 return 候选、6 个 lambda 候选，可能重叠；脚本为 3/0/0，测试为 2/1/0。没有把这些候选直接认定为缺陷。

最重要的统计限制：**语法数量不等于防御数量，也不等于可删除数量**。分类由人工按所有权和实际调用方判定，不给 314 个 if 强行贴防御标签，也不伪造三类全量占比。下文是已确认的重构位置和边界清单。

| 范围 | 文件 | try | catch | if | else | 三目 | 方法 | 长 | 复杂 | 长或复杂 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 生产 Java | 63 | 18 | 13 | 263 | 17 | 108 | 345 | 5 | 17 | 19 |
| tools/scripts | 10 | 0 | 0 | 35 | 1 | 13 | 18 | 2 | 4 | 4 |
| 测试 | 14 | 21 | 0 | 16 | 1 | 10 | 96 | 2 | 2 | 4 |
| 合计 | 87 | 39 | 13 | 314 | 19 | 131 | 459 | 9 | 23 | 27 |

主 agent 已交付的 Checkstyle main 基线为 411 项：108 三目、251 缺花括号、41 同声明多变量、11 长方法。108 三目与本次 Java AST 完全一致；其余不是本统计脚本的计数字段，不混入 try/if 总量。已核对本地 `config/checkstyle/readability.xml` 的 MethodLength 为 `max=60`、`countEmpty=false`，因此其 11 项与本次生产 Java 的 5 个“>80 物理行”方法不冲突。团队 lint 的 60 行是后续执行门槛，本次 80 行只是审查候选口径。Spotless/Google Java Format 的核对由主 agent 完成，本 agent 没有重跑格式任务。

审查分六组串行完成：启动/profile/装配；Drive/物理/输入；视觉/定位；自动/辅助；灯效；telemetry/tools/tests。公共 IO 与 profile 契约随对应模块读取。没有子 agent，没有修改生产源码、脚本或测试，没有运行部署或真实电压操作，也没有 commit/push。

## 2. 优先重构

这里的“优先”是重构顺序，不是缺陷严重度。静态可读性问题不冒充 P0/P1 功能缺陷；下面同时说明实际风险与保留条件。

### 2.1 灯效快照

**最高优先，②重复/掩盖错误，③类型表示。** `src/main/java/frc/robot/subsystems/lights/Lights.java:108-140` 的 render 先在 117 行调用每个候选的 `effect().get()`，121 行再次读取 winner 的 supplier；122 行把第二次读取的 null 变成黑色。`winner(String):147-157` 又实现了一遍过滤/排序并重新读取 supplier。

supplier 接口没有声明每次调用都返回相同值。一个 supplier 第一次返回效果、第二次返回 null 时，高优先级任务已夺走分区，但输出变黑，没有重新选低优先级任务。这是明确可构造的触发条件；当前 RobotContainer 的普通缓存读取未证明会触发，不能写成实机故障。

改法：每个 render 周期先冻结任务的 effect/progress，再做分区选优，形成 `ResolvedTask` 或 `RegionRender` 数据。无任务时显式生成空闲 render 数据，后续像素与日志不再反复 `winner == null`。提取 `sampleTasks(now)`、`selectWinner(region, snapshots)`、`renderRegion(region, resolved, now)`；`winner()` 查询同一判定实现或最近已渲染快照，明确查询语义。

这只需要小型 record 和私有方法，不需要每种任务一个子类。保留任务 source 唯一性、分区校验、租期、固定 tie-break、禁用时 persistent 规则、重连强制重绘。若继续允许 effect supplier 返回 null 表示不激活，应只在快照采样处解释一次；非有限进度的既有零填充也集中于该处。

验收：稳定 supplier 的输出与来源不变；每任务每周期采样次数可检查；取消/过期恢复低优先级任务；同级固定来源顺序；progress 可以下降，满格不意味着 READY；动画清理与重连仍覆盖。

### 2.2 自动选择

**最高优先，③字符串分派，②过大捕获范围。** `AutoSelector.java:74-102` 用选项字符串同时表达命令类别、动态/准静态、Drive/Steer、正反向和分段方式。`OPTIONS`、`startsWith/contains/endsWith`、构造参数之间存在多份规则。

改为静态 `AutoDefinition` 描述表，外部 NT 名称只查表一次。SysId 使用 `CharacterizationOptions`，字段用枚举表达模式、轴和方向；每次选择仍创建新 Command，不能缓存可变命令实例。表中同时描述普通路线与 continuous 的分段方式，消除在选择器、回放与测试中的重复构造。

`CharacterizeDrive.java:12-24, 39-46, 55-58` 的三个 boolean 和 6 个三目正是该变化点；初始化时冻结方向系数、结束期限、日志名称，execute 只计算命名的电压目标。动态/准静态的电压规律可用小枚举方法或纯函数，不建八种 Command 子类。

`AutoSelector.java:81-102` 的 catch 包住加载、分段和命令构造。保留未知选项/外部轨迹错误到安全 FAULT 命令的转换；把外部查询与加载隔离为明确边界，内部构造异常不要统一假扮“轨迹非法”。需要保底停机的入口可以记录独立的内部错误原因，不能静默继续成功。

`RobotContainer.java:244-264` 的 `instanceof AutoSequence` 进度发现改成选择器返回 `SelectedAuto(Command, progressSupplier)`，只有一个使用者时无需新增全局接口。这样灯效不依赖具体自动类，也不把 NaN 隐式当命令类别。保留未知联盟拒绝自动、每次启动冻结联盟、连续段不中断、最后 SETTLE 独立期限。

### 2.3 自动生命周期

**最高优先，③显式状态，①验证保留。** `AutoSequence.java:45-53, 73-137, 153-203, 214-268` 混用 `settle == null`、`nativeCommand == null`、`routineCommand == null`、`Double.isNaN(pausedAt)` 和 Result 表示资源状态、执行阶段、暂停和结束。

先用局部 `Phase` 枚举（未启动/跟踪/暂停/收敛/结束）和明确转换方法，不直接引入状态类层级。按真实动作拆为 `prepareSegments`、`validateContinuations`、`startRoutine`、`runTracking`、`runSettling`、`dispatchEvents`、`completeSegment`。Result 保留结果语义，不承担所有生命周期判定。

`initialize:83-137` 的大 catch 同时包含外部准备、内部资源启动和用户初始化。外部准备失败与启动失败分开记录，并让已启动资源恰好结束一次；不要在宽 catch 中删除停车。`execute:153-203` 的时钟倒退/大间隔/定位不足仍是不可删除的运行边界。

`progress:259-268` 与 `reflect:296-302` 的三目改为命名的段进度、符号系数与反射数组。镜像模块顺序仍为 FL、FR、BL、BR。事件缺少 handler 的空操作 `189` 可保留为明确“允许未绑定的标记”政策，不凭代码风格改成必抛异常。

验收重点是暂停恢复、取消、失败启动的释放、重复 initialize、事件一次、连续段速度和最终稳定到位。不能把 CONTINUE/SETTLE 这种自然业务选择换成类层级。

### 2.4 模型与配置

**高优先，③真实共享工厂，②重复内部校验。** 电机字符串到 DCMotor 的相同二选一出现在 `Drive.java:74-85`、`PhysicsWorld.java:38-43`、`ModelExport.java:18-21`。`RobotProfile.DriveModel:48-50` 已在构造时限制两种型号。

提取不持有设备、不读时钟的 `MotorModels.create(String)`，用穷举 switch 映射两种型号；返回新实例或明确可共享的不可变模型，不能共享控制器状态。未来增加型号只改这一个映射。profile 保留字符串序列化格式可避免本次无关的 checksum/回放迁移；如改枚举，必须明确兼容旧日志和模型文件。

`config/robots/Profiles.java:23-79` 的 7 个三目全部内联在配置构造参数中。先分别定义两台的少量差异数据（质量、惯量、驾驶速度、亮度、区域长度/起点），再传入共享构建函数。把 drive/modules/cameras/lights 各提成命名构建块，不用 `boolean secondary` 横贯 30 多个位置参数，也不复制整套 profile。第二台仍无虚构队号，两套均未 commissioned。

`RobotProfile.java:173-174` 重新检查 Region 已由紧凑构造器保证的范围，是可确认的②重复：保留 Region 单体合法性在 `139-148`；LightsConfig 只检查组合约束（同名、同槽、重叠、总硬件配置）。Gson record 恢复也必须经过同一构造规则，不能改为绕过构造器的“裸 DTO”。

`RobotProfile.json:203-208` 不需要包一层 `catch (Exception)` 把所有内部序列化错误改名。`sha256:227-234` 只捕获 JCA 的 `NoSuchAlgorithmException`，不要把 data 的编程错误等也统一吞成摘要算法异常。`fromJson:219-224` 是外部日志入口，保留上下文错误转换，收窄到预期解析/构造失败。

### 2.5 分析与验证

**高优先，②错误边界/缺测表示，①日志边界。** `LogAnalysis.main:75-289` 有 215 行、复杂度代理 56、嵌套 5。按配置读取、cycle 聚合、相机解析、耦合拟合、报告输出分块；可用一个局部 AnalysisAccumulator 持有统计状态，避免拆出几十个参数。

`LogAnalysis.java:193-216` 的 catch 包住 JSON 解析、质量判定、统计更新和 CSV 格式化。坏相机 JSON 可以记 Malformed 后继续；内部统计或输出错误不应同样计为“坏帧”。把 catch 只放在 `parseFrame` 边界，后续使用通过结构校验的 frame。

`151-179, 238-281` 用 fused 作为无真值时的 truth 默认值，又把缺测误差写成 0。JSON 已有样本数，不能笼统说它伪造了统计精度；但 CSV 没有 hasTruth/hasTarget 字段，0 容易被二次分析当作真实零误差。显式输出数据可用标志和缺值列，或采用带 presence 的 `ErrorSample`；保留“没有独立真值不计算误差”，不得从估计器生成物理真值。

`FiniteSimulation.main:24-168`、`ReplayRunner.main:45-195`、`FiniteRobotReplay.main:37-118` 分别拆命名配置、驱动周期、记录比较、验收输出。自动/手动两种执行方式是实际策略变化点，可用局部回调或小描述 record；公共比较指标用数据，别给每个日志键一个类。原生日志末尾 terminal-cycle 处理是库边界，保留并写中文短注释。

`tools/verify_assets.py:13-25`、`tools/verify_systemcore.py:11-31`、`tools/generate_trajectories.py:94-95` 和 `tools/summarize_validation.py:16-19` 用 Python assert 执行外部完整性/验收。`python -O` 会删除这些检查，可能继续打印 PASS 或导出报告；这是可确认的语言行为，不是单纯格式问题。

将这些校验改为显式 if + 带对象名/实际值的 ValueError/RuntimeError。这属于①必须保留且应更可靠的边界，不是删除防御。测试中的 JUnit assert 不同，不要照此删除。脚本现有 `subprocess.run(check=True)` 也应保留。

## 3. 防御分类

### 3.1 必要边界

以下①项不能因“函数复杂”或“已检查过”直接删除。可提取命名校验阶段，但每个条件必须保持含义、错误结果和日志可观测性。

| 边界 | 快照位置 | 保留内容 |
| --- | --- | --- |
| 身份与硬件装配 | `Startup.java:15-37, 40-72`；`RuntimeIdentity.java:8-27`；`IOFactory.java:14-81` | 未知队号/队号 0、profile 校验和、未 commissioning 不创建设备；REPLAY 不创建运动硬件；SIM 参数解析 |
| 配置合法性 | `RobotProfile.java:48-200`；`SensorFaults.java:17-42`；`VisionField.java:11-20` | 量纲/有限值、CAN 范围与重复、四模块、相机外参、字段布局、故障参数；仅消除 Region 的确切重复 |
| 输入与输出安全 | `Drive.java:99-119, 154-161, 198-223`；`DriveIOPhoenix.java:97-111, 136-153, 199-231` | 禁用停车、断连/重启、有限输出、队列上限、原始标定样本与位置样本有效性区别 |
| 定位时序 | `Localization.java:84-135, 139-173, 243-257` | 批次数组形状、有限值、单调时间、reset 前样本、未来/过期、历史越界、残差、旋转门限、预测期限 |
| 外部相机帧 | `CameraFrame.java:26-29, 44-79`；`LimelightFrame.java:20-65`；`Vision.java:57-99` | malformed JSON、字段、时间同步、帧时效、标签、场地、倾斜、单标签质量；每相机去重与排序 |
| 相机求解/交付 | `PhotonFrameSolver.java:28-58`；`VisionIOPhotonVisionSim.java:70-140`；`VisionIOLimelight.java:41-59` | 求解降级、曝光历史缺值、真实独立真值、队列限制、延迟交付和断连判定 |
| 外部轨迹/序列 | `TrajectoryRepository.java:23-97`；`AutoSequence.java:84-110, 155-163` | 实际字节/生成索引/模型 checksum、schema、四轮力、样本有限值/时序/约束/事件、连续边界、未知联盟 |
| 辅助与标定 | `DriveToPose.java:100-176`；`DriveWithHeading.java:45-60`；`WheelRadiusCalibration.java:28-69` | 冻结目标、定位不足、驾驶接管、稳定持续时间与实测速度、超时、原始标定缺值、零分母 |
| 灯效设备/租期 | `Lights.java:31-39, 68-75, 92-118, 142-145`；`LightsIOCANdle.java:33-58, 62-121` | Task/分区合法性、幂等释放、过期、模式、断连、配置重试、设备状态码、缓存失效、分配槽清理 |
| 生命周期释放 | `WithLights.java:20-42`；telemetry/test 的资源管理和 finally | 启动异常释放句柄并重抛、结束异常也释放；日志 writer 关闭、HAL/仿真环境恢复 |

视觉重复过滤并不全是②：CameraFrame 检查设备帧质量；Localization 检查估计器历史和融合残差，这是两个不同边界。每相机 capture 去重和融合 observation 排序也应保留各自入口契约。

`LimelightFrame.rejection/xyStdDev/yawStdDev` 目前生产适配器主要转换为 CameraFrame 后执行统一判定，但仍有测试及兼容用途。不要为了降低数量直接删除旧边界；先确认兼容策略，再让旧接口委托统一质量政策。两套协方差公式当前不同，不可当作无行为变化的机械合并。

### 3.2 重复与兜底

已确认②项优先清理；标明条件的项先建立契约。

| 位置 | 判定 | 可执行处理 |
| --- | --- | --- |
| `Lights.java:117-124, 147-157` | 重复动态求值、重复仲裁，第二次 null 改成黑色掩盖前后状态变化 | 单次快照、单一选优实现、显式空闲 render |
| `RobotProfile.java:173-174` | 重复已构造 Region 的内部合法性 | 删除确切重复的个体范围检查，保留集合组合校验 |
| `RobotProfile.java:203-208, 227-234` | 无外部恢复动作的宽异常包装 | json 不包装内部任意异常；摘要只捕获已声明的 JCA 异常 |
| `AutoSelector.java:81-102`、`AutoSequence.java:83-137`、`LogAnalysis.java:193-216` | 外部拒绝与内部程序/生命周期错误混在同一 catch | 收窄解析边界，内部失败另记原因并安全终止，保留资源释放 |
| `Drive.java:128-134` | 模块速度非四个时从底盘速度重建，可能掩盖畸形输入；当前 FakeDriveIO 也依赖“缺省无模块速度” | 区分明确缺测能力与非空错误形状；在 IO/日志输入归一化一次，再构造 generator 初始状态；不能直接删除兼容路径 |
| `LogAnalysis.java:151-179, 238-281` | 缺测真值/误差用有效形状的 0 表示，CSV 无 presence | 用缺测标志/空列；保留 Stats 样本数和不计算缺测误差 |
| `Robot.java:133-136` | final container 在成功构造后必非 null 的 close guard，属于内部生命周期候选 | 先确认构造失败与框架 close 契约，再决定是否删除；不当作已确认冗余 |
| `SeasonValidationTest.java:183-196, 267-295` | writer/null 分支重复，但 saveLog 是真实输出能力 | 用小日志 sink 表示开启/关闭，保证启用 writer 的 start/end 一次；不是删除日志异常释放 |

不把所有 `null` 和 NaN 都视为错误：缺测、动态不激活、尚未开始计时是合法业务状态。问题是它们在多个位置被重复解释，或把内部异常伪装成可恢复外部错误。

### 3.3 分派与类型

③的目标是把稳定分派放到对应所有者，不是把业务判断全部面向对象化。

| 实际变化点 | 位置 | 最小设计 |
| --- | --- | --- |
| 电机型号对应的统一物理模型 | `Drive.java:75-76`；`PhysicsWorld.java:41`；`ModelExport.java:19-20` | 单一纯 MotorModels 工厂，生产约束/独立物理/导出共用 |
| Auto 名称对应的类型与参数 | `AutoSelector.java:21-38, 74-95`；`CharacterizeDrive.java:12-24, 39-46` | 静态描述表 + options record/枚举，每次创建新命令 |
| continuous 的分段方式 | `AutoSelector.java:85-92`；`ReplayRunner.java:111-118`；`AutoSequenceTest.java:37-44`；`SeasonValidationTest.java:137-144` | 一个共享分段函数或已校验 PreparedAuto 数据，保留分段连续性验证 |
| 自动执行阶段与暂停 | `AutoSequence.java:45-53, 153-203, 214-268` | Phase + 转换方法，先不用状态子类 |
| 静态两台配置差异 | `Profiles.java:23-79` | 差异数据 record + 分块构建，不用一串 secondary 三目 |
| REAL/SIM/REPLAY、相机后端 | `Constants.java:16-19`；`IOFactory.java:14-81` | 保留既有工厂；提取 parseSimPlacement/createSimDrive/createRealCameras；穷举 mode switch 不需新类层级 |
| 朝向冻结/连续更新 | `DriveWithHeading.java:14-18, 38-48` | 初始化生成有效的 active heading supplier，命名 held/tracking 创建入口；仍检查外部 supplied heading 的合法性 |
| 灯效像素/硬件动画 | `LightEffect.java:58-80`；`LightsIOCANdle.java:62-121` | 命名头位置、颜色、物理索引；提取原生动画请求与静态色段写入，保留自然 Kind switch |
| 工具场景与报告 | `tools/generate_trajectories.py:19-34, 43-164`；`tools/summarize_validation.py:8-122` | 命名路线函数/配置表；生成采样、资产组织、校验和输出分块；不用一条路线一个类 |

保留普通判定：红方镜像、死区/零幅值、慢速、牵引力上限、稳定到位、锁轮优先、超时、断连。它们不是频繁变化的插件系统，不值得引入继承。

### 3.4 异常清单

全部 13 个 catch 均在生产 Java，测试的 21 个 try 全部是资源/恢复用途而不是“吞异常”。下表逐一覆盖 catch，混合边界不硬算成单一可删除类别。

| 文件与 catch 行 | 分类 | 处理 |
| --- | --- | --- |
| `RobotContainer.java:82` | ①场地加载边界，夹有内部 RuntimeException | 保留降级与 ConfigurationError；提取加载器，缩小捕获范围 |
| `AutoSelector.java:96` | ①外部选择/轨迹 + ②构造异常混捕 | 外部拒绝仍 FAULT 停车；内部构造问题单独标识 |
| `AutoSequence.java:134` | ①启动安全 + ②生命周期混捕 | 准备/启动分块；异常路径恰好释放已启动资源 |
| `TrajectoryRepository.java:56` | ①外部文件/schema/库解析边界 | 保留路径上下文与 cause，不机械删除 |
| `WithLights.java:24` | ①资源生命周期 | 关闭 handle 后重抛，保留 |
| `RobotProfile.java:206` | ②内部序列化宽包装 | 不包任意 Exception |
| `RobotProfile.java:222` | ①外部保存 profile 解析 | 保留上下文，限定预期解析/构造失败 |
| `RobotProfile.java:232` | ②算法初始化宽包装 | 只捕获 NoSuchAlgorithmException |
| `Startup.java:26` | ①外部 robots.json 文件读取 | 保留明确 IOException 转换 |
| `Startup.java:62` | ①外部 WPILOG 读取 | 保留明确 IOException 转换与缺元信息拒绝 |
| `CameraFrame.java:47` | ①外部 JSON/schema 边界 | 保留非法/null 帧拒绝，收窄预期异常 |
| `Vision.java:60` | ①逐坏帧隔离 | 保留坏帧诊断后继续其他帧，不捕获 consumer 执行 |
| `LogAnalysis.java:214` | ①坏帧隔离 + ②分析/CSV 混捕 | 只解析错误记 Malformed，内部输出错误传播 |

## 4. 分块与规范

### 4.1 方法分块

分块依据是职责和状态所有权，不是把 80 行方法机械拆成四个 20 行方法。以下是未在优先项展开的补充入口：

- `Localization.update:84-137` 拆批次形状、单样本构造、估计器更新、健康/历史失效。`observe:139-200` 拆观测输入、历史残差、初始化与正常融合、历史修正。校验顺序、拒绝原因、reset 时刻和 IMU 相关航向处理不变。
- `DriveToPose.execute:119-176` 拆 field 误差、受限目标速度、加速度斜坡、稳定到位、期限/结果；`within` 是自然业务判定，不用策略子类隐藏四个到位条件。
- `DriveIOPhoenix.updateInputs:116-197` 拆低频状态、硬件健康、缓存状态复制、主线程排队列/数组化。后台 telemetry 仍只复制缓存并入队，不能移入融合或额外主动读设备。
- `VisionIOPhotonVisionSim.updateInputs:70-140` 拆曝光队列、到期交付、故障偏移、输入封装。随机数调用顺序与种子必须保持，否则无算法改动也会改变对比样本。
- `AutoSequenceTest.bothModelsAndAllPathsTrackIndependentTruthAndSettle:27-131` 拆 scenario 构建、推进记录、独立真值指标、断言；参数化可减少包围层，但失败信息必须保留 profile/path/seed。
- `SeasonValidationTest.run:146-296` 拆记录 sink、周期运行、指标收集、报告；`batch:348-418` 用场景数据描述运行矩阵，门槛判定留在测试；`scriptedManual:420-494` 把分段摇杆时序命名为场景数据，不把测试期望交给生产控制代码自己算。
- `tools/generate_trajectories.py:43-164` 拆 project、sample、trajectory asset、Java index、写入/只读检查。`tools/summarize_validation.py:8-122` 拆读取+验证数据、指标汇总、表格、正文渲染，先验证再写报告。`tools/build_review_assets.py:15-53` 拆标称汇总图和路径图；`tools/verify_systemcore.py:11-39` 拆 ELF 解析和依赖汇总。

### 4.2 三目与临时表达式

本轮不修改格式。主 agent 后续改造应优先消除参数/return 中的条件临时表达式，再清理本地三目；转换为 if 后增加可读性，不增加分散分派。

按本次要求，“不能内联作参数/返回临时表达式”用于条件选择和非平凡计算/构造：先写命名变量或语义方法，再传参/返回。直接字段访问、已命名查询不强制再加无意义 alias。

重点位置：

- `Profiles.java:27-28, 37, 71, 75-76`：配置差异先命名。
- `Localization.java:184, 199, 213-224`：命名有效 yaw 标准差、接受原因与质量判定。质量可用 `qualityAt(now)` 的顺序 if，不用质量状态类。
- `DriverVelocity.java:25-36`：命名 speedScale、omega、field/robot velocity；零幅值避免除零仍保留。
- `DriveWithHeading.java:41, 47, 57`、`WheelRadiusCalibration.java:63-69, 83-88`：冻结/连续目标策略和结果映射分开命名。
- `LightEffect.java:62-78`、`Lights.java:120-134`、`LightsIOCANdle.java:73-87`：分别命名动画头位置、像素颜色、resolved task 和原生请求。
- `AutoSequence.java:95, 176, 263-265, 298-301`、`AutoSelector.java:93, 109`：先冻结 alliance/转换结果/符号/分段数据。
- `FiniteSimulation.java:25-35, 56-57, 78-79, 137-142`、`LogAnalysis.java:39-41, 62-71, 84-85, 157-179, 264-265`：参数默认值、可用数据、检查建议与 P99 先命名，避免嵌套三目。
- `FieldTransforms.java:11-15` 和 `DriverControls.java:88-90`：普通 if 即可，无需工厂。

所有三目的精确位置和候选上下文已在 JSON；不能用 grep 的 `?` 数量代替。必要的零分母/无数据分支只换写法，不删除。

### 4.3 中文短注释

复杂处加一两句说明“为什么/时序/不变量”，不要逐行翻译赋值。例如：

- Localization 正常融合前：“历史 IMU 已参与相机求解，只融合平移，避免重复使用航向。”
- AutoSequence 连续段转换前：“连续段立即发布下一段首目标，不插入停车周期。”
- DriveIOPhoenix 回调前：“回调只复制缓存；主线程记录和融合，满队列丢最旧样本。”
- 原生 replay 末尾：“终止表只保证最后周期可读，不再推进回放源。”
- CANdle 静态切换前：“只清理本模块分配的动画槽；失败时保留下一次重试机会。”

保留已有真实物理、单位与外部库边界注释中的信息，不把有用解释压成“安全检查”四个字。生成类注释不手改。

## 5. 交接与验证

本轮只做静态审查与语法统计，没有运行普通测试、闭环仿真、原生回放或实车；没有将已有验收报告当成本次通过证据。没有启动浏览器、HAL 或设备烟测。

建议主 agent 按 2.1 → 2.2/2.3 → 2.4 → 2.5 的顺序修改，每步保持一个可比较的行为范围。格式变化和算法变化分开归因，之后重新运行同口径统计生成 counts-after；不要用复杂度下降作为唯一通过条件。

验收路径：

1. 常规 Java 构建/格式与已有普通测试。变更灯效重点覆盖仲裁、租期、释放、断连恢复；变更装配覆盖未知/未 commissioned/REPLAY 不创建设备。
2. 自动/辅助覆盖 continuous、最终稳定到位、超时、驾驶接管、暂停/取消、重复运行和模式切换。失败原因日志不得因收窄 catch 丢失。
3. 定位/物理/模型改动按模块规则运行 `validateSeason` 和代表性原生 replay；完整 Robot replay 另验调度器、相机决定和灯效来源。新参数的回放输出不代表新运动闭环通过。
4. 共享 MotorModels/profile/生成器涉及导出时检查 `exportModels`、轨迹生成检查及 `tools/verify_assets.py`，核对文件/model checksum；生成文件只能由输入重生成。
5. 脚本完整性校验验证正常输入与故意错误输入的退出行为，并确认 `python -O` 不跳过外部校验。未运行的平台/实车动画仍标未验收。

报告复查：第一轮核对所有数字/逐文件总和/解析错误/方法阈值，修正 Python AST 共享上下文节点导致的嵌套误计，复杂方法从候选 25 修正为 23；第二轮按用户约束复查，明确自然判定保留、catch 范围、缺测兼容和 checksum 迁移条件。两轮均由本 agent 串行完成，不冒称独立 agent 或实车验证。实际工厂/record/Phase 名称为建议，不是已经存在的 API。

## 6. 数字附录

### 6.1 逐文件

“长/复杂/并集”是方法数量，不是源码行数。完整源码行数、SHA256、方法位置和每个分支位置见 JSON。

| 文件 | try | catch | if | else | 三目 | 方法 | 长 | 复杂 | 并集 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `scripts/generate_swerve.py` | 0 | 0 | 7 | 0 | 2 | 1 | 0 | 0 | 0 |
| `src/main/java/frc/robot/Constants.java` | 0 | 0 | 0 | 0 | 2 | 1 | 0 | 0 | 0 |
| `src/main/java/frc/robot/Main.java` | 0 | 0 | 0 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/Robot.java` | 0 | 0 | 3 | 0 | 0 | 10 | 0 | 0 | 0 |
| `src/main/java/frc/robot/RobotContainer.java` | 1 | 1 | 3 | 0 | 7 | 13 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/auto/AutoConstants.java` | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/auto/AutoSelector.java` | 1 | 1 | 6 | 1 | 2 | 5 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/auto/AutoSequence.java` | 1 | 1 | 22 | 4 | 7 | 14 | 0 | 1 | 1 |
| `src/main/java/frc/robot/commands/auto/TrajectoryFollower.java` | 0 | 0 | 0 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/auto/TrajectoryRepository.java` | 1 | 1 | 12 | 0 | 0 | 3 | 0 | 1 | 1 |
| `src/main/java/frc/robot/commands/drive/CharacterizeDrive.java` | 0 | 0 | 2 | 0 | 6 | 5 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/drive/DriveToPose.java` | 0 | 0 | 13 | 3 | 0 | 13 | 0 | 1 | 1 |
| `src/main/java/frc/robot/commands/drive/DriveWithHeading.java` | 0 | 0 | 1 | 0 | 3 | 6 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/drive/DriverVelocity.java` | 0 | 0 | 0 | 0 | 5 | 3 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/drive/LockWheels.java` | 0 | 0 | 0 | 0 | 0 | 4 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/drive/ResetDriverHeading.java` | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/drive/TeleopDrive.java` | 0 | 0 | 1 | 0 | 0 | 4 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/drive/WheelRadiusCalibration.java` | 0 | 0 | 2 | 0 | 4 | 5 | 0 | 0 | 0 |
| `src/main/java/frc/robot/commands/lights/WithLights.java` | 2 | 1 | 1 | 0 | 0 | 4 | 0 | 0 | 0 |
| `src/main/java/frc/robot/config/IOFactory.java` | 0 | 0 | 7 | 0 | 2 | 4 | 0 | 0 | 0 |
| `src/main/java/frc/robot/config/LoopClock.java` | 0 | 0 | 0 | 0 | 0 | 3 | 0 | 0 | 0 |
| `src/main/java/frc/robot/config/RobotProfile.java` | 3 | 3 | 23 | 0 | 1 | 13 | 0 | 3 | 3 |
| `src/main/java/frc/robot/config/RobotProfiles.java` | 0 | 0 | 1 | 0 | 1 | 3 | 0 | 0 | 0 |
| `src/main/java/frc/robot/config/RuntimeIdentity.java` | 0 | 0 | 1 | 0 | 2 | 4 | 0 | 0 | 0 |
| `src/main/java/frc/robot/config/Startup.java` | 2 | 2 | 8 | 1 | 0 | 3 | 0 | 0 | 0 |
| `src/main/java/frc/robot/config/robots/Profiles.java` | 0 | 0 | 0 | 0 | 7 | 4 | 0 | 0 | 0 |
| `src/main/java/frc/robot/controls/DriverControls.java` | 0 | 0 | 0 | 0 | 1 | 14 | 0 | 0 | 0 |
| `src/main/java/frc/robot/controls/DriverIO.java` | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 0 |
| `src/main/java/frc/robot/controls/DriverIOGamepad.java` | 0 | 0 | 1 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/field/FieldTransforms.java` | 0 | 0 | 0 | 0 | 1 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/localization/Localization.java` | 0 | 0 | 17 | 2 | 5 | 20 | 0 | 2 | 2 |
| `src/main/java/frc/robot/localization/VisionObservation.java` | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 0 |
| `src/main/java/frc/robot/simulation/PhysicsWorld.java` | 0 | 0 | 6 | 0 | 4 | 19 | 0 | 0 | 0 |
| `src/main/java/frc/robot/simulation/SensorFaults.java` | 0 | 0 | 2 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/drive/Drive.java` | 0 | 0 | 9 | 0 | 4 | 24 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/drive/DriveConstants.java` | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/drive/DriveIO.java` | 0 | 0 | 0 | 0 | 0 | 9 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java` | 0 | 0 | 5 | 0 | 1 | 7 | 1 | 0 | 1 |
| `src/main/java/frc/robot/subsystems/drive/DriveIOSim.java` | 0 | 0 | 3 | 0 | 1 | 11 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/drive/PhoenixConfiguration.java` | 0 | 0 | 0 | 0 | 1 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/drive/PhoenixModuleRequest.java` | 0 | 0 | 0 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/drive/PhoenixSmoke.java` | 1 | 0 | 3 | 0 | 1 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/lights/LightColor.java` | 0 | 0 | 1 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/lights/LightEffect.java` | 0 | 0 | 1 | 0 | 4 | 7 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/lights/Lights.java` | 0 | 0 | 12 | 0 | 5 | 13 | 0 | 1 | 1 |
| `src/main/java/frc/robot/subsystems/lights/LightsIO.java` | 0 | 0 | 0 | 0 | 0 | 3 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/lights/LightsIOCANdle.java` | 0 | 0 | 11 | 1 | 2 | 6 | 0 | 1 | 1 |
| `src/main/java/frc/robot/subsystems/lights/LightsIOSim.java` | 0 | 0 | 4 | 0 | 0 | 4 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/vision/CameraFrame.java` | 1 | 1 | 11 | 0 | 0 | 9 | 0 | 1 | 1 |
| `src/main/java/frc/robot/subsystems/vision/LimelightFrame.java` | 0 | 0 | 12 | 0 | 1 | 4 | 0 | 2 | 2 |
| `src/main/java/frc/robot/subsystems/vision/PhotonFrameSolver.java` | 0 | 0 | 3 | 1 | 1 | 3 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/vision/Vision.java` | 1 | 1 | 3 | 0 | 1 | 4 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/vision/VisionConstants.java` | 0 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/vision/VisionField.java` | 0 | 0 | 1 | 0 | 0 | 3 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/vision/VisionIO.java` | 0 | 0 | 0 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/vision/VisionIOGroup.java` | 0 | 0 | 0 | 0 | 0 | 3 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/vision/VisionIOLimelight.java` | 0 | 0 | 1 | 0 | 0 | 3 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/vision/VisionIOPhotonVision.java` | 0 | 0 | 0 | 0 | 0 | 3 | 0 | 0 | 0 |
| `src/main/java/frc/robot/subsystems/vision/VisionIOPhotonVisionSim.java` | 0 | 0 | 5 | 0 | 0 | 3 | 0 | 1 | 1 |
| `src/main/java/frc/robot/telemetry/FiniteRobotReplay.java` | 1 | 0 | 5 | 0 | 0 | 5 | 1 | 0 | 1 |
| `src/main/java/frc/robot/telemetry/FiniteSimulation.java` | 1 | 0 | 12 | 1 | 10 | 3 | 1 | 1 | 1 |
| `src/main/java/frc/robot/telemetry/LogAnalysis.java` | 1 | 1 | 17 | 0 | 13 | 6 | 1 | 1 | 1 |
| `src/main/java/frc/robot/telemetry/ModelExport.java` | 0 | 0 | 0 | 0 | 1 | 2 | 0 | 0 | 0 |
| `src/main/java/frc/robot/telemetry/ReplayRunner.java` | 1 | 0 | 12 | 3 | 2 | 7 | 1 | 1 | 1 |
| `src/test/java/frc/robot/RobotContainerTest.java` | 0 | 0 | 1 | 0 | 0 | 15 | 0 | 0 | 0 |
| `src/test/java/frc/robot/commands/auto/AutoSequenceTest.java` | 4 | 0 | 1 | 0 | 1 | 7 | 1 | 0 | 1 |
| `src/test/java/frc/robot/commands/drive/DriveAssistTest.java` | 3 | 0 | 0 | 0 | 0 | 6 | 0 | 0 | 0 |
| `src/test/java/frc/robot/config/RobotProfilesTest.java` | 0 | 0 | 0 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/test/java/frc/robot/config/StartupWpilogTest.java` | 1 | 0 | 1 | 0 | 0 | 4 | 0 | 0 | 0 |
| `src/test/java/frc/robot/localization/LocalizationTest.java` | 0 | 0 | 0 | 0 | 0 | 5 | 0 | 0 | 0 |
| `src/test/java/frc/robot/simulation/PhysicsWorldTest.java` | 2 | 0 | 0 | 0 | 0 | 6 | 0 | 0 | 0 |
| `src/test/java/frc/robot/subsystems/lights/LightsTest.java` | 3 | 0 | 0 | 0 | 0 | 5 | 0 | 0 | 0 |
| `src/test/java/frc/robot/subsystems/vision/CameraFrameTest.java` | 1 | 0 | 0 | 0 | 0 | 5 | 0 | 0 | 0 |
| `src/test/java/frc/robot/subsystems/vision/LimelightFrameTest.java` | 0 | 0 | 0 | 0 | 0 | 7 | 0 | 0 | 0 |
| `src/test/java/frc/robot/subsystems/vision/PhotonPhysicsSimTest.java` | 1 | 0 | 0 | 0 | 0 | 2 | 0 | 0 | 0 |
| `src/test/java/frc/robot/subsystems/vision/VisionTest.java` | 2 | 0 | 3 | 0 | 0 | 7 | 0 | 0 | 0 |
| `src/test/java/frc/robot/support/FakeDriveIO.java` | 0 | 0 | 0 | 0 | 0 | 7 | 0 | 0 | 0 |
| `src/test/java/frc/robot/validation/SeasonValidationTest.java` | 4 | 0 | 10 | 1 | 9 | 18 | 1 | 2 | 3 |
| `tools/build_review_assets.py` | 0 | 0 | 2 | 0 | 1 | 4 | 0 | 1 | 1 |
| `tools/check_documentation.py` | 0 | 0 | 6 | 0 | 0 | 1 | 0 | 0 | 0 |
| `tools/generate_trajectories.py` | 0 | 0 | 10 | 1 | 5 | 4 | 1 | 1 | 1 |
| `tools/lock_vendors.py` | 0 | 0 | 1 | 0 | 0 | 2 | 0 | 0 | 0 |
| `tools/summarize_validation.py` | 0 | 0 | 1 | 0 | 1 | 1 | 1 | 1 | 1 |
| `tools/validate_full_robot.py` | 0 | 0 | 2 | 0 | 1 | 1 | 0 | 0 | 0 |
| `tools/validate_replays.py` | 0 | 0 | 1 | 0 | 1 | 1 | 0 | 0 | 0 |
| `tools/verify_assets.py` | 0 | 0 | 1 | 0 | 0 | 2 | 0 | 0 | 0 |
| `tools/verify_systemcore.py` | 0 | 0 | 4 | 0 | 2 | 1 | 0 | 1 | 1 |

### 6.2 方法候选

下表完整列出按阈值识别的 27 个方法；它们是人工审查入口，不是 27 个缺陷。复杂度高的外部 guard chain 保留，按阶段命名即可。

| 文件与方法 | 行号 | 物理行 | 复杂度代理 | 嵌套 | 标记 |
| --- | --- | ---: | ---: | ---: | --- |
| `src/main/java/frc/robot/commands/auto/AutoSequence.java` `execute` | 153-203 | 51 | 16 | 4 | 复杂 |
| `src/main/java/frc/robot/commands/auto/TrajectoryRepository.java` `validate` | 61-97 | 37 | 23 | 3 | 复杂 |
| `src/main/java/frc/robot/commands/drive/DriveToPose.java` `execute` | 119-176 | 58 | 17 | 2 | 复杂 |
| `src/main/java/frc/robot/config/RobotProfile.java` `DriveModel` | 48-87 | 40 | 18 | 2 | 复杂 |
| `src/main/java/frc/robot/config/RobotProfile.java` `LightsConfig` | 158-178 | 21 | 17 | 3 | 复杂 |
| `src/main/java/frc/robot/config/RobotProfile.java` `RobotProfile` | 181-201 | 21 | 17 | 3 | 复杂 |
| `src/main/java/frc/robot/localization/Localization.java` `update` | 84-137 | 54 | 21 | 3 | 复杂 |
| `src/main/java/frc/robot/localization/Localization.java` `observe` | 139-200 | 62 | 26 | 2 | 复杂 |
| `src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java` `updateInputs` | 116-197 | 82 | 10 | 2 | 长 |
| `src/main/java/frc/robot/subsystems/lights/Lights.java` `render` | 108-140 | 33 | 19 | 3 | 复杂 |
| `src/main/java/frc/robot/subsystems/lights/LightsIOCANdle.java` `render` | 62-121 | 60 | 15 | 3 | 复杂 |
| `src/main/java/frc/robot/subsystems/vision/CameraFrame.java` `rejection` | 52-79 | 28 | 27 | 2 | 复杂 |
| `src/main/java/frc/robot/subsystems/vision/LimelightFrame.java` `parse` | 20-51 | 32 | 18 | 2 | 复杂 |
| `src/main/java/frc/robot/subsystems/vision/LimelightFrame.java` `rejection` | 53-65 | 13 | 15 | 1 | 复杂 |
| `src/main/java/frc/robot/subsystems/vision/VisionIOPhotonVisionSim.java` `updateInputs` | 70-140 | 71 | 11 | 4 | 复杂 |
| `src/main/java/frc/robot/telemetry/FiniteRobotReplay.java` `main` | 37-118 | 82 | 13 | 3 | 长 |
| `src/main/java/frc/robot/telemetry/FiniteSimulation.java` `main` | 24-168 | 145 | 41 | 3 | 长、复杂 |
| `src/main/java/frc/robot/telemetry/LogAnalysis.java` `main` | 75-289 | 215 | 56 | 5 | 长、复杂 |
| `src/main/java/frc/robot/telemetry/ReplayRunner.java` `main` | 45-195 | 151 | 21 | 3 | 长、复杂 |
| `src/test/java/frc/robot/commands/auto/AutoSequenceTest.java` `bothModelsAndAllPathsTrackIndependentTruthAndSettle` | 27-131 | 105 | 6 | 3 | 长 |
| `src/test/java/frc/robot/validation/SeasonValidationTest.java` `run` | 146-296 | 151 | 11 | 2 | 长 |
| `src/test/java/frc/robot/validation/SeasonValidationTest.java` `batch` | 348-418 | 71 | 22 | 4 | 复杂 |
| `src/test/java/frc/robot/validation/SeasonValidationTest.java` `scriptedManualProducesRawDriverAndMotionLogsForBothProfiles` | 420-494 | 75 | 10 | 4 | 复杂 |
| `tools/build_review_assets.py` `plot` | 15-53 | 39 | 19 | 3 | 复杂 |
| `tools/generate_trajectories.py` `generate` | 43-164 | 122 | 30 | 5 | 长、复杂 |
| `tools/summarize_validation.py` `main` | 8-122 | 115 | 45 | 2 | 长、复杂 |
| `tools/verify_systemcore.py` `main` | 11-39 | 29 | 21 | 3 | 复杂 |
