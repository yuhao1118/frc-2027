# 逐文件处置清单

基线为提交 `715ac1e` 的 204 个跟踪文件；本任务新文档不计入该基线。每个基线文件恰好列一次，额外的被忽略资产单列。

处置含义：**保留**＝有实际职责或标准工具消费者；**修改**＝清理内部冗余及失效说明；**删除**＝移除文件和调用入口；**重生成**＝用官方工具替换原文件；**归档**＝保留历史内容迁入 `.trae`。

“保留”不代表本轮运行验收通过。“归档”不删除历史事实，也不保留可执行检查工具。

用户确认 CTRE 方案 A，并将路线收敛为 straight / arc。最终 204 项已逐一处置：保留 93、修改 70、删除 23、重生成 5、归档 13；无遗漏、无重复，13 项归档均有历史副本。实际运行范围与桌面限制见 report。

## 1. 工具链、配置与活跃说明

| 基线文件 | 处置 | 依据与动作 |
| --- | --- | --- |
| `.editorconfig` | 保留 | 标准编辑器配置 |
| `.gitattributes` | 保留 | Git 文本换行配置 |
| `.gitignore` | 修改 | 保留标准忽略，清理旧 validation 约定，统一非开发输出到 `.trae` |
| `.vscode/launch.json` | 保留 | WPILib 调试入口，未自行实现仿真 |
| `.vscode/settings.json` | 保留 | IDE/JNI/格式配置，实际引用标准 Google XML |
| `.wpilib/wpilib_preferences.json` | 保留 | 标准 WPILib 队号和语言输入 |
| `AGENT-HANDOFF.md` | 修改 | 保留原始用户要求，补本次资产边界与历史授权范围，修正归档链接 |
| `AGENTS.md` | 修改 | 删除自建模型/导出/校验导航，明确官方工具和普通 Java 参数 |
| `ARCHITECTURE.md` | 修改 | 统一参数来源说明，保留周期、线程与独立真值边界 |
| `README.md` | 修改 | 删除旧导出、假生成和自定义 ZIP 命令，改为官方应用制作路线 |
| `WPILib-License.md` | 保留 | 框架许可证 |
| `build.gradle` | 修改 | 移除自建任务、Checkstyle、额外备份、失效 JVM 参数与标签；保留标准 build/run/test/deploy/replayWatch |
| `config/checkstyle/readability.xml` | 删除 | 项目追加的检查规则 |
| `config/checkstyle/suppressions.xml` | 删除 | 只服务于上述规则 |
| `config/format/java-google-style.xml` | 保留 | 标准 Google 格式；VS Code 实际读取 |
| `dashboards/advantagescope/README.md` | 修改 | 保留软件导入说明，移除自建布局校验要求和迁移后的旧引用 |
| `dashboards/advantagescope/auto.json` | 保留 | AdvantageScope 原生布局格式 |
| `dashboards/advantagescope/drive.json` | 保留 | AdvantageScope 原生布局格式 |
| `dashboards/advantagescope/vision.json` | 保留 | AdvantageScope 原生布局格式 |
| `docs/AGENTS.md` | 修改 | 删除来源校验和及项目文档检查器要求 |
| `docs/ctre-integration.md` | 修改 | 改为选定的单一实车参数入口，删除模型导出与 Python 轨迹生成链 |
| `docs/guidance/calibration.md` | 修改 | 参数写回有效来源，模型变化后在官方 Choreo 重求解 |
| `docs/guidance/code-style.md` | 修改 | 删除 Checkstyle/verifyJavaStyle 入口，保留可读性要求与标准 Spotless |
| `docs/guidance/development.md` | 修改 | 删除 exportModels 和资产检查；更新标准工具操作流程 |
| `docs/guidance/git-workflow.md` | 修改 | 任务方案入库，非开发报告/截图/结果统一被忽略 |
| `docs/guidance/localization-walkthrough.md` | 修改 | 逐来源去重归 Vision，定位保留历史和 reset 边界 |
| `docs/guidance/tuning.md` | 修改 | 删除 SHA256、配置恢复和不存在的 nextInspection 要求 |
| `docs/reference/coordinates-config.md` | 修改 | 删除完整 profile JSON/SHA256 回放契约，改为原始输入重算 |
| `docs/reference/logging.md` | 修改 | 清理已删配置/校验日志说明，保留实际原始输入与分层输出 |
| `docs/reference/module-template.md` | 修改 | 参数维护采用普通 Java Config，移除自建导出/校验约定 |
| `docs/reference/templates/Mechanism.java.template` | 保留 | 开发模板，不模拟厂商文件或建立配置格式 |
| `generation/ctre/TunerConstants.java.raw` | 重生成 | 已调用官方 corvus；参数进入 A 实车 |
| `generation/ctre/swerve.json` | 保留 | A 的标准 corvus 输入，真实 IO 使用官方输出 |
| `generation/models/6766-A.json` | 删除 | 项目自定义格式，只服务假轨迹生成器 |
| `gradle/wrapper/gradle-wrapper.jar` | 保留 | 官方 Gradle Wrapper |
| `gradle/wrapper/gradle-wrapper.properties` | 保留 | 标准 Wrapper 配置及框架下载行为 |
| `gradlew` | 保留 | 标准 Gradle 启动脚本 |
| `gradlew.bat` | 保留 | 标准 Windows 启动脚本 |
| `pyproject.toml` | 修改 | Ruff 标准配置，范围随剩余 CLI 包装调整；没有 Python 后删除无用配置 |
| `scripts/generate_swerve.py` | 修改 | 保留官方调用/必要集成；支持独立 A/B 输入，已删除 shape 检查和模拟常量模板 |
| `settings.gradle` | 保留 | 标准 Gradle 插件仓库和平台查找 |
| `simgui-ds.json` | 保留 | WPILib 仿真工具格式 |
| `tools/check_documentation.py` | 删除 | 自建死链、版本及来源数量检查 |
| `tools/generate_trajectories.py` | 删除 | 自写曲线/求导/轮力/Choreo 文件，未调用官方求解器 |
| `tools/verify_java_style.py` | 删除 | 自建正则风格检查 |
| `tools/verify_systemcore.py` | 删除 | 自建 ZIP/ELF/依赖检查，仍要求已不存在文件 |
| `validation/systemcore.json` | 归档 | 旧自建检查结果，不作为当前运行证据 |
| `vendordeps/AdvantageKit.json` | 保留 | 官方 vendor 依赖 |
| `vendordeps/ChoreoLib.json` | 保留 | 官方轨迹库依赖，实际装载新导出 |
| `vendordeps/CommandsV2.json` | 保留 | WPILib Commands v2 标准组件配置 |
| `vendordeps/PathplannerLib.json` | 保留 | 官方 generator 依赖 |
| `vendordeps/Phoenix6.json` | 保留 | 官方设备依赖，不打补丁 |
| `vendordeps/VisionRuntime.json` | 保留 | 核对 GradleRIO alpha8 的标准依赖后确认这些视觉 Java/JNI 不在默认集合，未发现可删重复；普通视觉仿真测试已通过 |
| `vendordeps/photonlib.json` | 保留 | 官方视觉依赖 |

## 2. 历史任务文档

开发任务的 spec/plan/research/tasks/test-plan/验收 report 保留历史内容，并添加被本次资产规则替代的说明。纯可读性报告、统计与展示材料归档；旧数字不改写。

| 基线文件 | 处置 | 依据与动作 |
| --- | --- | --- |
| `specs/20261130-agent-handoff/review.md` | 修改 | 历史需求评审，标明旧工具约定已替代，修正引用 |
| `specs/20261130-readability-refactor/audit-after.md` | 归档 | 纯专项审查与哈希统计报告 |
| `specs/20261130-readability-refactor/audit-before.md` | 归档 | 纯专项审查报告 |
| `specs/20261130-readability-refactor/capture_after.py` | 删除 | 可执行 SHA256 检查，依赖本机 /tmp 脚本 |
| `specs/20261130-readability-refactor/counts-after-by-file.md` | 归档 | 逐文件统计结果 |
| `specs/20261130-readability-refactor/counts-after.json` | 归档 | 旧逐文件哈希与计数，不重算 |
| `specs/20261130-readability-refactor/counts-before.json` | 归档 | 旧基线统计，不改写 |
| `specs/20261130-readability-refactor/counts.png` | 归档 | 统计图片 |
| `specs/20261130-readability-refactor/document-review-round1.md` | 归档 | 纯文档体检结果 |
| `specs/20261130-readability-refactor/document-review-round2.md` | 归档 | 纯文档体检结果 |
| `specs/20261130-readability-refactor/figure-sources.json` | 归档 | 图表来源与哈希结果，不是配置 |
| `specs/20261130-readability-refactor/plan-writing-review.md` | 归档 | 纯写作评审 |
| `specs/20261130-readability-refactor/report.md` | 归档 | 可读性展示报告；保留历史结论 |
| `specs/20261130-season-starter/migration.md` | 修改 | 保留迁移事实，标明旧生成/验证要求已替代 |
| `specs/20261130-season-starter/plan.md` | 修改 | 保留历史方案，添加当前资产规则替代说明 |
| `specs/20261130-season-starter/research.md` | 修改 | 保留调研依据，失效入口明确为历史 |
| `specs/20261130-season-starter/robotcontainer-assembly-plan.md` | 修改 | 保留开发方案，修正现行导航与历史界限 |
| `specs/20261130-style-acceptance/status.md` | 修改 | 保留阶段验收事实，旧哈希/工具通过不作为当前规范 |
| `specs/20261130-style-acceptance/style-evidence.json` | 归档 | 纯风格统计结果 |
| `specs/20261202-vision-sim-nt-field/plan.md` | 修改 | 历史开发顺序，旧工具要求加替代说明 |
| `specs/20261202-vision-sim-nt-field/report.md` | 修改 | 历史交接记录，不改旧成绩 |
| `specs/20261202-vision-sim-nt-field/research.md` | 修改 | 保留实际源码依据，标旧入口 |
| `specs/20261202-vision-sim-nt-field/spec.md` | 修改 | 历史规范标明自建检查已被替代 |
| `specs/20261202-vision-sim-nt-field/tasks.md` | 修改 | 历史完成状态保留，不让旧工具成为新任务 |
| `specs/20261202-vision-sim-nt-field/test-plan.md` | 修改 | 历史验证要求标旧，不延续自建检查 |
| `specs/20261202-vision-simplify/report.md` | 修改 | 保留实施记录与历史边界，修正失效引用 |
| `specs/20261203-field-assembly/plan.md` | 修改 | 历史开发方案，删除现行生成入口指向 |
| `specs/20261203-field-assembly/report.md` | 修改 | 保留实际验收事实，旧检查仅作历史 |
| `specs/20261203-field-assembly/research.md` | 修改 | 保留场地来源与装配依据，更新导航 |
| `specs/20261203-field-assembly/spec.md` | 修改 | 场地收敛约束保留，资产约定引用当前规则 |
| `specs/20261203-field-assembly/tasks.md` | 修改 | 保留完成记录与历史检查说明 |
| `specs/20261203-field-assembly/test-plan.md` | 修改 | 保留场地功能验证，标旧额外检查入口 |
| `specs/20261203-vision-target-logging/plan.md` | 修改 | 标签新契约保留，清理旧取证工具入口 |
| `specs/20261203-vision-target-logging/report.md` | 修改 | 保留实际验收事实，原始证据已在 `.trae`，标旧检查 |
| `specs/20261203-vision-target-logging/research.md` | 修改 | 保留来源调研，更新当前导航 |
| `specs/20261203-vision-target-logging/spec.md` | 修改 | 保留逐相机三维新契约，自建检查不再生效 |
| `specs/20261203-vision-target-logging/tasks.md` | 修改 | 保留历史完成事实，旧工具仅作历史 |
| `specs/20261203-vision-target-logging/test-plan.md` | 修改 | 保留输入、显示和回放功能要求，取消哈希取证要求 |

## 3. 部署资源与生成类

| 基线文件 | 处置 | 依据与动作 |
| --- | --- | --- |
| `src/main/deploy/README.md` | 修改 | 删除无消费者描述，说明官方路线制作与 Java 模型 |
| `src/main/deploy/choreo/6766-A.chor` | 重生成 | 官方 Choreo 应用已创建并保存模型；标准路点输入由官方 CLI 求解 |
| `src/main/deploy/choreo/arc.traj` | 重生成 | 官方求解弧线路线 |
| `src/main/deploy/choreo/continuous.traj` | 删除 | 用户不需要复杂样例；连续参考由算法测试覆盖 |
| `src/main/deploy/choreo/figure8.traj` | 删除 | 用户将范围收敛为两条简单测试路径 |
| `src/main/deploy/choreo/return.traj` | 删除 | 删除旧复杂路线资源及菜单 |
| `src/main/deploy/choreo/rotateTranslate.traj` | 删除 | 赛季路线开题后自行设计 |
| `src/main/deploy/choreo/straight.traj` | 重生成 | 官方求解直线场景 |
| `src/main/deploy/choreo/visionBlindSpot.traj` | 删除 | 视觉退化继续由功能测试覆盖，不预制专用复杂路线 |
| `src/main/deploy/fields/practice.json` | 删除 | 没有源码/测试消费者，FieldAssembly 读取内置官方布局 |
| `src/main/deploy/pathplanner/6766-A-model.json` | 删除 | 自定义 drive/moduleOrder 格式，没有消费者 |
| `src/main/java/frc/robot/generated/ChoreoVars.java` | 删除 | 自写生成类，全仓库无调用方 |
| `src/main/java/frc/robot/generated/SwerveSimulationConstants.java` | 删除 | A：共享值从标准模块常量投影为普通模型；B：Java 定义。均不再自建生成类 |
| `src/main/java/frc/robot/generated/TunerConstants.java` | 重生成 | 官方 corvus 再生成，A 实车直接使用标准参数 |

## 4. 生产代码与模块规则

| 基线文件 | 处置 | 依据与动作 |
| --- | --- | --- |
| `src/main/java/frc/robot/Constants.java` | 保留 | 启动模式和周期解析，不是资产校验 |
| `src/main/java/frc/robot/Main.java` | 保留 | WPILib 标准入口 |
| `src/main/java/frc/robot/Robot.java` | 保留 | AKit 原始输入回放及调度事件日志；Gson 仍有用途 |
| `src/main/java/frc/robot/RobotContainer.java` | 修改 | ROUTES 收敛为 straight / arc；组合根与周期顺序保留 |
| `src/main/java/frc/robot/commands/drive/CharacterizeDrive.java` | 保留 | 实际辨识命令，有效样本/超时属行为 |
| `src/main/java/frc/robot/commands/drive/DriveCommands.java` | 保留 | 底盘命令构造，不维护第二份资产规则 |
| `src/main/java/frc/robot/commands/drive/DriveToPose.java` | 保留 | 定位质量、到位、接管和停车 |
| `src/main/java/frc/robot/commands/drive/DriveWithHeading.java` | 保留 | 朝向辅助与退出条件 |
| `src/main/java/frc/robot/commands/drive/FollowTrajectory.java` | 保留 | 原生轨迹跟随、缺失 FAULT、生命周期 |
| `src/main/java/frc/robot/commands/drive/TeleopDrive.java` | 保留 | 实际驾驶请求 |
| `src/main/java/frc/robot/commands/drive/WheelRadiusCalibration.java` | 修改 | 使用投影后的各模块中心距离，删除已移除轮距字段的调用；有效样本和除零门槛保留 |
| `src/main/java/frc/robot/commands/lights/WithLights.java` | 保留 | 异常和取消时释放资源，try/finally 有实际职责 |
| `src/main/java/frc/robot/controls/ControlsAssembly.java` | 保留 | 模式装配 |
| `src/main/java/frc/robot/controls/DriverControls.java` | 保留 | 已记录输入与按钮 |
| `src/main/java/frc/robot/controls/DriverIO.java` | 保留 | AKit 输入接口 |
| `src/main/java/frc/robot/controls/DriverIOGamepad.java` | 保留 | 标准手柄读取 |
| `src/main/java/frc/robot/field/FieldAssembly.java` | 保留 | 标准 WPILib 必需布局装配 |
| `src/main/java/frc/robot/field/FieldConstants.java` | 保留 | 实际场地与练习点选择 |
| `src/main/java/frc/robot/field/FieldGeometry.java` | 保留 | 场地查询；显示 ID 和解算 ID 输入不同，不能相互替代 |
| `src/main/java/frc/robot/field/FieldTransforms.java` | 保留 | 已确认的联盟变换 |
| `src/main/java/frc/robot/localization/AGENTS.md` | 修改 | 明确相机去重所有者，保留原生回放和时间边界 |
| `src/main/java/frc/robot/localization/Localization.java` | 修改 | 删除第二份 lastCamera 来源时间表；保留 reset/history/批次/时效 |
| `src/main/java/frc/robot/localization/VisionObservation.java` | 保留 | 已筛选的观测类型 |
| `src/main/java/frc/robot/opmode/RobotOpMode.java` | 保留 | WPILib 原生模式生命周期 |
| `src/main/java/frc/robot/opmode/auto/ArcOpMode.java` | 保留 | 原生自动入口，使用重生成路线 |
| `src/main/java/frc/robot/opmode/auto/ContinuousOpMode.java` | 删除 | 用户不需要复杂样例路线 |
| `src/main/java/frc/robot/opmode/auto/Figure8OpMode.java` | 删除 | 菜单只保留两条简单路径 |
| `src/main/java/frc/robot/opmode/auto/HoldAuto.java` | 保留 | 停车自动入口 |
| `src/main/java/frc/robot/opmode/auto/ReturnOpMode.java` | 删除 | 对应旧资源删除 |
| `src/main/java/frc/robot/opmode/auto/RotateTranslateOpMode.java` | 删除 | 赛季路线开题后添加 |
| `src/main/java/frc/robot/opmode/auto/StraightOpMode.java` | 保留 | 直线自动入口 |
| `src/main/java/frc/robot/opmode/teleop/DriverTeleop.java` | 保留 | 原生遥控生命周期 |
| `src/main/java/frc/robot/opmode/utility/DriveDynamicForwardOpMode.java` | 保留 | SysId 配置入口，不重复实现辨识算法 |
| `src/main/java/frc/robot/opmode/utility/DriveDynamicReverseOpMode.java` | 保留 | SysId 配置入口 |
| `src/main/java/frc/robot/opmode/utility/DriveQuasistaticForwardOpMode.java` | 保留 | SysId 配置入口 |
| `src/main/java/frc/robot/opmode/utility/DriveQuasistaticReverseOpMode.java` | 保留 | SysId 配置入口 |
| `src/main/java/frc/robot/opmode/utility/SteerDynamicForwardOpMode.java` | 保留 | SysId 配置入口 |
| `src/main/java/frc/robot/opmode/utility/SteerDynamicReverseOpMode.java` | 保留 | SysId 配置入口 |
| `src/main/java/frc/robot/opmode/utility/SteerQuasistaticForwardOpMode.java` | 保留 | SysId 配置入口 |
| `src/main/java/frc/robot/opmode/utility/SteerQuasistaticReverseOpMode.java` | 保留 | SysId 配置入口 |
| `src/main/java/frc/robot/opmode/utility/WheelRadiusOpMode.java` | 保留 | 轮径命令原生入口 |
| `src/main/java/frc/robot/pathplanning/AGENTS.md` | 修改 | 删除自建生成器与确定性资产保证，改为官方 Choreo |
| `src/main/java/frc/robot/pathplanning/GatedTrajectoryFollower.java` | 保留 | validateGate 为运动过点/停点逻辑，不是资产 verify |
| `src/main/java/frc/robot/pathplanning/TrajectoryConstants.java` | 保留 | 实际跟随器参数 |
| `src/main/java/frc/robot/pathplanning/TrajectoryRepository.java` | 保留 | 直接用 Choreo.loadTrajectory，无自建版本扫描 |
| `src/main/java/frc/robot/simulation/PhysicsWorld.java` | 修改 | 删除内部固定四轮/步长检查，保留独立轮力物理与动态约束 |
| `src/main/java/frc/robot/simulation/SensorFaults.java` | 保留 | 显式故障输入边界的一次检查 |
| `src/main/java/frc/robot/subsystems/drive/AGENTS.md` | 修改 | 参数来源和生成指引随 CTRE 选择统一 |
| `src/main/java/frc/robot/subsystems/drive/Drive.java` | 保留 | 唯一底盘资源、标准 generator、运行故障与限速 |
| `src/main/java/frc/robot/subsystems/drive/DriveAssembly.java` | 保留 | 模式/commissioning 与外部初始位姿解析边界 |
| `src/main/java/frc/robot/subsystems/drive/DriveConfig.java` | 修改 | 删除固定扫描/JSON往返；推荐从标准模块常量取得共有模型值并删重复硬件参数；保留 A/B、标定版本与不可变列表 |
| `src/main/java/frc/robot/subsystems/drive/DriveIO.java` | 保留 | 可记录原始输入与输出接口 |
| `src/main/java/frc/robot/subsystems/drive/DriveIOCombatA.java` | 修改 | 直接传入 A 官方底盘与四轮常量 |
| `src/main/java/frc/robot/subsystems/drive/DriveIOCombatB.java` | 修改 | 直接传入独立 B 官方底盘与四轮常量 |
| `src/main/java/frc/robot/subsystems/drive/DriveIOPhoenix.java` | 修改 | CTRE 选定来源落地，保留设备有效性、时钟与缓存采样 |
| `src/main/java/frc/robot/subsystems/drive/DriveIOSim.java` | 修改 | 删除多余 samplingHz 参数/检查，采样频率由 DriveConfig 决定 |
| `src/main/java/frc/robot/subsystems/drive/MotorModels.java` | 修改 | 电机映射保留，文件说明删去已移除的模型导出 |
| `src/main/java/frc/robot/subsystems/drive/PhoenixSmoke.java` | 删除 | 自建平台/原生设备烟测工具 |
| `src/main/java/frc/robot/subsystems/lights/AGENTS.md` | 修改 | 固定配置扫描删除，动态资源和释放边界保留 |
| `src/main/java/frc/robot/subsystems/lights/LightColor.java` | 修改 | 删除固定调色板通道 guard，保留颜色与 packed |
| `src/main/java/frc/robot/subsystems/lights/LightEffect.java` | 修改 | 删除全 Kind 通用构造 guard，保留效果与像素计算 |
| `src/main/java/frc/robot/subsystems/lights/Lights.java` | 保留 | 动态任务冲突、租期、仲裁与渲染属于真实职责 |
| `src/main/java/frc/robot/subsystems/lights/LightsAssembly.java` | 保留 | 模式与真实设备装配 |
| `src/main/java/frc/robot/subsystems/lights/LightsConfig.java` | 修改 | 删除固定字段/分区扫描与 JSON 往返，保留数据和不可变列表 |
| `src/main/java/frc/robot/subsystems/lights/LightsIO.java` | 保留 | 实际 IO 契约 |
| `src/main/java/frc/robot/subsystems/lights/LightsIOCANdle.java` | 保留 | 标准厂商配置与恢复 |
| `src/main/java/frc/robot/subsystems/lights/LightsIOCombatA.java` | 保留 | A 硬件边界 |
| `src/main/java/frc/robot/subsystems/lights/LightsIOCombatB.java` | 保留 | B 硬件边界 |
| `src/main/java/frc/robot/subsystems/lights/LightsIOSim.java` | 保留 | 灯效功能仿真，非框架文件仿造 |
| `src/main/java/frc/robot/subsystems/vision/AGENTS.md` | 修改 | 明确去重只在 Vision，继续逐相机三维输入与日志 |
| `src/main/java/frc/robot/subsystems/vision/FrameObservation.java` | 修改 | 删除 solve 构造非空检查，保留真实帧质量及标准 Solver |
| `src/main/java/frc/robot/subsystems/vision/Vision.java` | 保留 | 原始输入后的质量/去重所有者，保留标准 TagPoses 输出 |
| `src/main/java/frc/robot/subsystems/vision/VisionAssembly.java` | 保留 | 必需共享 Field 与模式装配 |
| `src/main/java/frc/robot/subsystems/vision/VisionConfig.java` | 修改 | 删除 backend、固定扫描和 JSON 往返 |
| `src/main/java/frc/robot/subsystems/vision/VisionIO.java` | 保留 | 标准 AutoLog 原始输入契约 |
| `src/main/java/frc/robot/subsystems/vision/VisionIOCombatA.java` | 保留 | A 相机边界 |
| `src/main/java/frc/robot/subsystems/vision/VisionIOCombatB.java` | 保留 | B 相机边界 |
| `src/main/java/frc/robot/subsystems/vision/VisionIOGroup.java` | 保留 | 组合相机索引，保留来源 |
| `src/main/java/frc/robot/subsystems/vision/VisionIOPhotonVision.java` | 保留 | 使用官方读取 API 与 Solver |
| `src/main/java/frc/robot/subsystems/vision/VisionIOPhotonVisionSim.java` | 保留 | 使用官方 PhotonCameraSim API，非手写相机协议 |
| `src/main/java/frc/robot/subsystems/vision/VisionSimProducer.java` | 保留 | 曝光历史和延迟交付，标准 API 集成 |
| `src/main/java/frc/robot/telemetry/ModelExport.java` | 删除 | 只导出自定义模型供假轨迹脚本使用 |

## 5. 普通测试

| 基线文件 | 处置 | 依据与动作 |
| --- | --- | --- |
| `src/test/java/frc/robot/RobotContainerTest.java` | 保留 | 组合根与调度行为 |
| `src/test/java/frc/robot/RobotIdentityTest.java` | 修改 | 删除 JSON 往返，保留实际 A/B 工厂和未标定边界 |
| `src/test/java/frc/robot/commands/drive/DriveAssistTest.java` | 保留 | 接管、到位与实际物理；没有调用拟删除的四参数构造 |
| `src/test/java/frc/robot/commands/drive/FollowTrajectoryTest.java` | 保留 | 内存官方类型样本仅用于功能测试，不导出假 .traj |
| `src/test/java/frc/robot/field/FieldTest.java` | 保留 | 标准临时序列化与几何测试，不依赖 practice.json |
| `src/test/java/frc/robot/localization/LocalizationTest.java` | 修改 | 来源去重断言迁至 Vision 链路，reset/history/失联等继续验证 |
| `src/test/java/frc/robot/pathplanning/GatedTrajectoryFollowerTest.java` | 保留 | 运动门/连续参考/稳定停点行为 |
| `src/test/java/frc/robot/simulation/PhysicsWorldTest.java` | 保留 | 独立真值与退化行为 |
| `src/test/java/frc/robot/subsystems/lights/LightsTest.java` | 修改 | 删除只验证负颜色 guard 的断言，保留像素/动画/资源回归 |
| `src/test/java/frc/robot/subsystems/vision/FrameObservationSolverTest.java` | 保留 | 实际解算质量与标签行为 |
| `src/test/java/frc/robot/subsystems/vision/FrameObservationTest.java` | 修改 | 删除 solve 非空 guard 用例，保留有限值/时间/高度等真实拒绝 |
| `src/test/java/frc/robot/subsystems/vision/PhotonPhysicsSimTest.java` | 保留 | 标准 PhotonVision 与物理真值验证 |
| `src/test/java/frc/robot/subsystems/vision/VisionSimTest.java` | 保留 | 实际仿真读写与延迟 |
| `src/test/java/frc/robot/subsystems/vision/VisionTagInputsTest.java` | 保留 | 新标签契约与 AutoLog 往返，不是自建配置序列化 |
| `src/test/java/frc/robot/subsystems/vision/VisionTest.java` | 保留 | 既有真实链路测试已覆盖重复/乱序只融合一次，删除下游去重后重新运行通过 |
| `src/test/java/frc/robot/support/FakeDriveIO.java` | 保留 | JUnit 测试替身，不代替官方生成工具 |

## 6. 被忽略的补充资产

这部分不计入 204 个基线文件。通过限定范围的工作区文件搜索发现，没有读取厂商缓存或修改历史日志。

| 工作区对象 | 处置 | 依据与动作 |
| --- | --- | --- |
| `.trae/verification/vision-target/check_documents.py` | 删除 | 第二份项目文档校验 |
| `.trae/verification/vision-target/complete_records.py` | 删除 | 手写 WPILOG 二进制截断解析 |
| `.trae/verification/vision-target/run_java.py` | 删除 | 本机硬编码、旧进程 classpath 缓存与复用 |
| `.trae/verification/vision-target/DescribeLog.java` | 删除 | 一次性日志探针，非运行模块 |
| `.trae/verification/vision-target/InspectVision.java` | 删除 | 一次性 NT/日志取证探针 |
| `.trae/verification/vision-target/CompareLogs.java` | 删除 | 自建日志一致性比较 |
| `.trae/verification/vision-target/org/littletonrobotics/junction/CheckOutputs.java` | 删除 | 借框架包名实现的项目输出检查 |
| `.trae/verification/vision-target/classes/` | 删除 | 上述探针的编译缓存 |
| `.trae/verification/vision-target/classpath.txt` | 删除 | 旧进程缓存，只服务 run_java |
| `.trae/verification/vision-target/` 其余日志、JSON结果、截图和保存布局 | 保留 | 历史证据或标准软件布局，不用于新验收 |
| `.trae/environments/run.json` | 保留 | TRAE 运行工具读取的标准动作配置，包装现有 Gradle 入口 |
| `.trae/environments/run.md` | 修改 | 同步官方新路线起点和现行说明，不沿用旧生成/验收结论 |
| `.trae/report.md` 和 `.trae/specs/` 历史报告 | 保留 | 已在非开发归档位置，更新仍有效的导航链接 |
| `.claude/` | 保留 | 本轮为空，没有遗留执行工具 |
| `build/`、`.gradle/`、`.tools/` | 保留 | 标准构建、依赖与官方工具缓存，非自建源码 |
| `logs/` | 保留 | 原始日志不因清理重算或改写 |

实施后新增的普通 IO 类或链路测试按实际需要命名，不再新增模型 JSON、来源清单、校验脚本或模拟生成模板。

本次新增的标准资产不计入基线：`generation/ctre/swerve-b.json` 是 B 的官方输入，`TunerConstantsB.java.raw` 与 `generated/TunerConstantsB.java` 由 corvus 生成并集成。两台车均保持未标定，不虚构 B 测量值。
