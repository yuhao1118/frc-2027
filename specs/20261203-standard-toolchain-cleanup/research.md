# 标准工具链清理调研

本文件记录基线审计与方案阶段的一手依据，以下“当前”指清理前的 `715ac1e`。实际实施结果见 report；用户已授权执行，并将路线收敛为 straight / arc。

## 1. 调研范围

调研基线为提交 `715ac1e`，起始分支 `feature/vision-sim-nt-field`；方案分支为 `refactor/standard-toolchain-spec`。方案阶段未修改实现，随后实施在 `refactor/standard-toolchain-cleanup` 分支进行。

`git ls-files` 共列出 **204 个文件**：96 个 Java 文件（生产 80、测试 16）、55 个 Markdown、23 个 JSON、6 个 Python、7 个 `.traj`、1 个 `.chor`，另有 Gradle、XML、模板和框架启动文件。

同时检查被忽略的 `.trae/verification/vision-target/`，发现 3 个 Python 和 4 个 Java 取证工具。框架下载缓存、编译产物、原始日志不作为项目自建源码；Git 历史不重写。

### 1.1 用户确认的边界

- 标准工具需要的配置和输入文件可以保留，即使由项目填写。范围包括 corvus 输入、WPILib 队号、IDE 设置、AdvantageScope 布局、Ruff 配置。
- 删除自建资产、风格、打包检查，删除只服务于无调用方接口的序列化检查；保留标准 Spotless、JUnit。
- 删除项目追加的 Checkstyle 规则。
- 保留机器人运行所需的条件判断和必要的输入检查，同时继续精简无意义的运行时参数校验。
- 本轮交付改造 spec，实施需另外获得用户确认。方案不设计旧配置兼容、回填或过渡接口。

## 2. 生成链

当前实际依赖关系如下。箭头表示读取或调用，不表示来源受标准工具认可。

```mermaid
flowchart LR
    C[Java DriveConfig] --> E[ModelExport]
    E --> J[generation/models JSON]
    J --> P[Python generate_trajectories]
    P --> H[chor 项目与 7 条 traj]
    P --> M[自定义 PathPlanner model JSON]
    P --> V[自写 ChoreoVars]
    I[corvus 标准输入 JSON] --> W[generate_swerve 包装]
    W --> N[官方 corvus]
    N --> T[TunerConstants 原始输出]
    W --> S[自写 SwerveSimulationConstants]
    S --> C
```

### 2.1 Python 代替 Choreo

`tools/generate_trajectories.py` 没有调用 Choreo 程序、CLI 或求解器。它自己定义直线、圆弧、八字、回环等曲线，用五次时间律采样，通过中心差分求速度、加速度，再按质量和惯量分配轮力。

该脚本还手工拼装 Choreo 项目和轨迹的 JSON 字段，包括版本、配置、waypoints、splits、events、samples。格式能被读取，不代表经过 Choreo 求解。

实际输出为：

| 输出 | 现状 |
| --- | --- |
| `src/main/deploy/choreo/6766-A.chor` | Python 构造的 Choreo 项目 |
| `straight.traj` | 501 个脚本样本 |
| `arc.traj` | 601 个脚本样本 |
| `figure8.traj` | 1,601 个脚本样本 |
| `rotateTranslate.traj` | 701 个脚本样本 |
| `return.traj` | 1,201 个脚本样本 |
| `continuous.traj` | 601 个脚本样本；splits 为 `[0, 300]` |
| `visionBlindSpot.traj` | 1,601 个脚本样本；不在当前 DS 路线菜单 |
| `src/main/deploy/pathplanner/6766-A-model.json` | 根字段只有 `drive`、`moduleOrder`；项目自定义格式 |
| `src/main/java/frc/robot/generated/ChoreoVars.java` | Python 自写的常量类，全仓库无调用方 |

七条路径都包含名为 `midpoint` 的事件；跟随器读取的业务事件是 `pass`、`settle`，二者不应混淆。`continuous` 当前整条执行，跟随器没有因 splits 自动拼接两个命令。

这些轨迹应通过官方 Choreo 重新制作，不能只删除脚本后继续把原文件称作官方生成产物。官方求解后样本数量、时间和轮力将变化，旧数值验收不能沿用。

证据：

- 清理前的 Python 曲线、求导、轮力和资产写出可从基线读取：`git show 715ac1e:tools/generate_trajectories.py`；该文件现已删除。
- [路径缓存](../../src/main/java/frc/robot/pathplanning/TrajectoryRepository.java)直接调用 `Choreo.loadTrajectory`。
- [当前自动规则](../../src/main/java/frc/robot/pathplanning/AGENTS.md)说明路线按整条执行、末端自动补 settle。
- [Choreo 官网](https://choreo.autos/)定义它为服从动力学约束的轨迹规划器。
- 本机缓存的 ChoreoLib `2027.0.0-alpha-3` 官方 sources.jar 中，`choreo/Choreo.java:87–107` 实现装载及异常报告，`:138–155` 检查轨迹版本；项目不需要再复制这套版本检查。

### 2.2 无消费者的模型文件

`src/main/java/frc/robot/telemetry/ModelExport.java` 的唯一入口是 Gradle `exportModels`，只输出 `generation/models/6766-A.json`，给前述 Python 生成器读取。

`Drive` 构造 PathPlanner `RobotConfig` 时直接使用 Java `DriveConfig` 和标准 API，没有读取 deploy 中的 `6766-A-model.json`。因此移除 Python 生成器后，导出器、任务和两种模型 JSON 都没有运行用途。

`src/main/deploy/fields/practice.json` 也没有源码消费者。当前 `FieldAssembly` 用 WPILib `Field.loadField(FieldConstants.LAYOUT)`，选择内置 2026 Rebuilt welded；`FieldTest` 用临时目录序列化该布局，没有读取 practice 文件。deploy README 把 practice 称为夹具，已经与实际测试不符。

### 2.3 corvus 包装的两部分

`scripts/generate_swerve.py` 的主生成调用确实执行官方 corvus：

```text
corvus swerve java -i generation/ctre/swerve.json -o generation/ctre/TunerConstants.java.raw
```

脚本下载官方二进制、选择宿主平台、转发进程退出码，属于允许的 CLI 包装。其输入采用 corvus 格式，不属于本次禁止的自定义 schema。

但包装内部还有两段项目行为：

- `integrate_ctre` 调整 package，移除生成的 `CommandSwerveDrivetrain` 工厂，并用正则匹配次数检查“生成器形状”。这项检查不是 corvus 要求。
- `simulation_constants` 自己读 JSON、换算单位、拼接 `SwerveSimulationConstants.java`。文件明确注明 `Not CTRE output`，不属于官方生成产物。

`SwerveSimulationConstants` 只有 `DriveConfig` 调用其五个数值常量，里面的 `moduleTranslations()` 没有调用方。删除该生成模板后，共享值由有效来源构造普通 Java 模型；采用生成方案时直接读取标准模块常量，不手抄第二份数值。

更深一层的重复是：`DriveIOPhoenix` 使用 `TunerConstants` 的只有 `TunerSwerveDrivetrain` 设备子类。它从 `DriveConfig` 重建全部模块配置，不使用生成类中的 `FrontLeft` 等官方模块常量。

这意味着当前大部分 corvus 输入变更不会影响实车配置。处理这一重复涉及参数来源的选择，已单独向用户询问：让官方输出真正用于实车，或继续使用 CTRE Builder API 并删掉重复生成链。

用户随后要求核对官方及队伍实践。补充调研确认 CTRE 生成文件本身使用 Builder，254/1678 实际消费标准生成模块常量；6328 的手工 Java 参数对应自己的轮组控制结构。当前建议改为保留生成来源并修正真实 IO 消费关系，完整证据见 [CTRE 参数维护调研](ctre-parameter-research.md)。

共享模型参数可以从标准模块常量投影为普通数据，替代自建 SwerveSimulationConstants，不再复制五个数字。官方允许生成后继续标定，与本仓库禁止手改的维护规则存在区别；改变项目规则仍需用户确认。

证据：

- [corvus 包装](../../scripts/generate_swerve.py)。
- [DriveConfig 共享几何](../../src/main/java/frc/robot/subsystems/drive/DriveConfig.java)。
- [Phoenix 设备构造](../../src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java#L63-L145)。
- [CTRE 官方 changelog](https://api.ctr-electronics.com/changelog#20260918)确认 corvus `26.70.0` 支持 WPILib 2027 alpha7，并更新生成的 TunerConstants；这不证明项目的后处理检查是官方要求。

## 3. 自建检查与残留

### 3.1 活跃工具

| 入口 | 检查内容 | 实际依赖 |
| --- | --- | --- |
| `tools/verify_java_style.py` | 用正则检查中文文件头、正文全限定类型名 | Gradle `verifyJavaStyle`，再挂到 `check` |
| `tools/check_documentation.py` | Markdown 死链；限定 AdvantageScope 版本、游戏、来源数量 | 文档手工调用，未挂构建 |
| `tools/verify_systemcore.py` | ZIP 内容、ELF 架构、动态依赖、固定库名 | 输出 `validation/systemcore.json` |
| `src/main/java/frc/robot/subsystems/drive/PhoenixSmoke.java` | 自写有界原生设备烟测 | Gradle `phoenixSmoke` |
| `config/checkstyle/readability.xml` | 方法行数、三目位置、花括号等项目追加规则 | Gradle Checkstyle 插件 |
| `config/checkstyle/suppressions.xml` | 放宽测试的方法长度检查 | 前述自定义规则 |

SystemCore 检查仍要求 `deploy/robots.json`，但这个文件已经不存在，因此不能把保留下来的旧结果解释为当前检查通过。

`packageSystemCore` 是项目定义的 ZIP 任务，并不是 GradleRIO 标准部署产物。它重复收集 Java 依赖、原生 ZIP、deploy 资源和生成来源；JAR 中还额外备份 generation、scripts、tools。清理时需把这些入口与文档同时处理。

标准 `build`、`test`、`spotlessCheck`、Gradle Wrapper 下载检查、Choreo 自己的解析检查应继续使用。文件名含 `verify` 不是唯一判据，行为的所有者才是。

### 3.2 历史清理任务

上一轮清理在源码中删掉哈希逻辑，但 `specs/20261130-readability-refactor/capture_after.py` 仍然：

- 导入 `hashlib`；
- 计算每个源码文件及基线文件的 SHA256；
- 比较清理前后文件哈希；
- 再次读取输入，检查基线是否被改动；
- 输出 `counts-after.json`，写入逐文件哈希。

脚本还依赖 `/tmp/frc_readability_audit_20261130.py`，不是可移植的项目工具。

对应的 counts JSON、图、figure-sources、style-evidence 等属于历史取证材料，不是机器人配置或框架产物。迁出开发目录后保留历史记录，但不继续保留可执行的哈希检查。

### 3.3 被忽略的取证工具

`.trae/verification/vision-target/` 仍有：

- `check_documents.py`：又一份文档文件/死链校验。
- `complete_records.py`：自己解析 WPILOG 二进制头和记录尺寸，截去不完整尾部；没有使用 WPILib/AdvantageKit 的标准读取 API。
- `run_java.py`：抓正在运行的机器人进程 classpath，保存缓存，再运行 Java；包含本机路径和旧 classpath 复用。
- `DescribeLog.java`、`InspectVision.java`、`CompareLogs.java`、`org/littletonrobotics/junction/CheckOutputs.java`：历史取证探针。

这组入口也要进入处置清单，避免只检查 Git 跟踪文件。原始日志和历史 JSON 结果不因清理工具而改写。

## 4. 运行时参数

### 4.1 固定配置的通用检查

全仓库调用搜索表明，三个模块配置都由固定 Java `combatA()` / `combatB()` 工厂构建；没有用户 JSON 配置加载入口。

| 位置 | 来源与重复点 | 改造方向 |
| --- | --- | --- |
| `DriveConfig.DriveModel` | 固定 Java 常量；电机字符串还会被 `MotorModels.create` 的穷举映射检查 | 删重复型号检查和自建通用配置扫描，保留模型数据与标准 API 映射 |
| `DriveConfig.ModuleCalibration` / 外层构造器 | 固定四轮 Java 列表，重复扫描 ID、偏置、数量、冲突 | 删通用检查，保留 `List.copyOf` 的不可变所有权 |
| `VisionConfig.Camera` / 外层构造器 | 固定三个相机；backend 固定 PhotonVision，除检查外没有消费者 | 删无用途的 backend 字段及通用扫描，保留真实相机数据 |
| `LightsConfig.Region` / 外层构造器 | 固定 Java 分区，通用检查覆盖名字、槽位、重叠、亮度、颜色顺序 | 精简固定配置检查，保留不可变集合 |
| 三个配置类的 `json()` / `fromJson()` | 仅 `RobotIdentityTest` 调用；Robot 回放不调用 | 整组删除，测试改为实际工厂/装配行为 |

`Robot` 的 Gson 仍用于调度事件 JSON 日志。因此不能因删除配置序列化和 ModelExport 就删除整个 Gson 依赖。

补充统计：DriveConfig、VisionConfig、LightsConfig 分别包含 13、6、7 处 IllegalArgumentException 抛出位置；LightEffect、LightColor、FrameObservation、DriveIOSim 各 1 处，PhysicsWorld 2 处，共 32 处。统计包含待删除 JSON 恢复接口的错误包装，不是每周期执行次数。

`DriveConfig.calibrationVersion()` 由 Robot 写入元数据，`VisionConfig.id()` 用于模拟相机名称，二者仍有实际用途；不能随序列化接口一起删掉。

### 4.2 内部算法的重复保护

| 位置 | 真实调用关系 | 判断 |
| --- | --- | --- |
| `DriveIOSim` 显式 samplingHz 构造参数 | 只由内部构造链传入 `DriveModel.odometryHz()`，后者仅返回 100/250 | 删除额外参数与枚举值检查 |
| `PhysicsWorld.step(dt)` | 生产端只由 DriveIOSim 按既定子步调用 | 删除每个子步重复的固定步长检查 |
| `PhysicsWorld.setTargets` | Drive/标准 generator 与内部锁轮都给四轮数组 | 删除内部固定数组大小检查 |
| `LightEffect` 构造器 | 固定工厂；周期中的状态灯还会重复创建实例 | 删对所有 Kind 一律检查全部参数的通用构造器检查 |
| `LightColor` 构造器 | 生产端只使用类内固定调色板 | 删固定通道扫描及只验证该 guard 的断言 |
| `FrameObservation` 构造器 | Solver 与组合 IO 用显式策略枚举；回放走标准结构体 | 删重复 `solve == null` 检查及对应 guard 测试 |
| Vision 与 Localization 的来源时间去重 | 两层都保存同一来源的最后时间；生产来源只有 Vision → Drive 队列 → Localization | 可把相机去重明确放在 Vision，Localization 只留 reset/history 时间边界；同步调整测试 |

最后一项必须维护“同一帧只融合一次”，不能仅因两个方法名字相似就删除判断。

### 4.3 必要运行行为

下列检查读取动态设备数据或决定业务状态，保留：

- Phoenix 采样处的有限值、信号有效性与连接状态。
- `Logger.processInputs` 后的轮组批次数组一致性边界；它面向回放恢复的数据，而不是已知固定 Java 常量。
- Localization 的采样顺序、reset 时间、历史范围和数据过期。
- `FrameObservation.rejection` 的真实视觉有限值、时间、场地/高度质量筛选；Solver 的标签有效性与可靠单标签选择。
- 标定时的原始样本可用性、除零门槛、取消和超时。
- Drive 禁用、失联停车、限速和电压范围。
- `Lights.submit` 的重复 source 和未知 region 判定，防止动态资源占用错误；租期、模式切换释放和设备恢复。
- `SensorFaults` 作为显式故障注入接口的一次性输入检查。
- `DriveAssembly` 对外部 `frc.sim.pose` 字符串的解析。
- `GatedTrajectoryFollower.validateGate` 判断机器人有没有实际过点/稳定停住，属于运动控制，不能按名字当作资产 verify 删除。

显示标签 ID 筛选与解算标签合法性处理的输入列表不同，不能相互取代。

## 5. 文档与标准配置

### 5.1 活跃文档的错误说明

已定位：

- README、根 AGENTS、底盘/自动 AGENTS、development、calibration、CTRE 接入指南仍指向模型导出、Python 轨迹生成或自建检查。
- `docs/AGENTS.md` 仍要求图表“保存来源校验和”，并要求自写文档检查工具。
- `docs/reference/coordinates-config.md` 仍声称回放读取完整 profile JSON 和 SHA256；与当前 Robot 的原生 AdvantageKit 回放实现不符。
- `docs/guidance/tuning.md` 仍描述配置/轨迹模型 SHA256，末尾提到已经没有实现的 `nextInspection`。
- deploy README 称 practice 为序列化夹具、PathPlanner model 为模型核对入口、ChoreoVars 为自动常量；没有对应消费者。
- `build.gradle` 仍透传没有 Java 读取端的 `frc.sim.profile`，普通 test 仍排除已经不存在的 `validation`、`replay-validation` 标签。
- 历史 specs 中仍有 `generation/vendors.lock.json`、`tools/verify_assets.py`、旧包路径和旧配置恢复要求；这些不应继续成为当前工程规范。

处理历史记录时应标明它已被后续方案替代，保留发生过的事实；纯报告、截图和结果迁入 `.trae`。不把旧验收数字改写成此次清理已通过。

### 5.2 配置来源区分

用户已同意保留以下标准配置：

- Gradle 构建/Wrapper、官方 vendordeps、WPILib 工程偏好。
- VS Code、EditorConfig、Git attributes/ignore、Ruff。
- AdvantageScope 保存的布局，保留真实软件格式；取消项目对版本和来源数量的硬编码检查。
- 标准 Google 格式配置；项目追加 Checkstyle 规则另行删除。
- corvus 标准输入是否继续存在，取决于底盘参数来源的选择。

`vendordeps/VisionRuntime.json` 是本项目填写的 GradleRIO vendordep，名字为 `6766 PhotonVision native runtime`，`jsonUrl` 为空。它补充 apriltag、cscore、cameraserver 和 OpenCV 官方依赖。

用户允许标准工具需要的配置，但这份文件仍可能包含重复声明。它不能仅凭标准 JSON 结构就被认定为官方发布产物，也不能在没有核对 Java/JNI 解析与桌面加载前直接删掉。

`vendordeps/CommandsV2.json` 同样 `jsonUrl` 为空，但它是 WPILib Commands v2 标准组件选择配置。空 URL 不是判断自建配置的充分条件。

### 5.3 官方行为的证据

- [WPILib 格式化指南](https://docs.wpilib.org/en/stable/docs/software/advanced-gradlerio/code-formatting.html)：允许在标准 Gradle 构建中使用 Spotless 与 Google Java Format，也介绍 `spotlessCheck`。这与项目追加的正则校验有明确区别。
- [Choreo 官方文档](https://choreo.autos/)：路线由官方应用规划并遵守动力学约束。当前网站部分 CLI 子页面抓取为空，因此本方案不会写未经确认的 CLI 命令。
- [CTRE changelog](https://api.ctr-electronics.com/changelog#20260918)：确认所用 corvus/Phoenix 的 2027 alpha 版本来源。
- 本机 PhotonLib 同版本官方 sources.jar 中，`PhotonCameraSim.java:419` 为 `process`，`:675–687` 为 `submitProcessedFrame`。当前 Java SIM 直接调用这些 API，未自写相机投影或 PhotonVision 协议；这是标准 API 集成。

独立轮力物理模型是机器人仿真实现，不是 Python 假造 Choreo 输出。此次清理仍需保持独立真值、原始输入记录及标准 PhotonVision 仿真，不应连同生成脚本一起删掉。

`FollowTrajectoryTest` 在内存中通过 Choreo 官方 `Trajectory` / `SwerveSample` 类型创建算法样本，不写 `.traj` 文件，属于功能测试夹具，继续保留。

`.vscode/settings.json` 实际引用 `config/format/java-google-style.xml`，后者是标准编辑器格式配置，不是无人读取文件。被忽略的 `.trae/environments/run.json` 由 TRAE 标准运行工具读取，转调 Gradle，不属于自建机器人配置；`.claude/` 当前为空。限定范围的全工作区 Python/脚本搜索未发现清单之外的其他执行脚本。

## 6. 本轮证据限制

本轮执行了文件清单、全文搜索、源码/配置阅读、官方来源阅读和调用追踪，没有运行旧 verify、重新生成资产、启动/重启仿真或操作真实硬件。

“已找到消费者”“没有生产调用方”和“框架 API 行为”分别由源码搜索、实际构造关系和同版本官方源码支持。轨迹重新生成、JNI 加载和控制效果的通过结论只能由实施后的实际验证填写。
