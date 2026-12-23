# 实施任务

[Full Spec r6](spec.md) · [设计](plan.md) · [验收](test-plan.md)

## r6 已实施

[验收报告与剩余风险](report.md)

同一 PR 按依赖顺序推进，每一步同步改调用方和测试。以 757d7b7 为行为基线。

1. [x] FR-10　保存 r5 的服务名、运行参数、设备顺序、典型日志字段和 Zed 对照。查现有场景记录，缺少可比样本时补同输入基线。
2. [x] FR-9　抽出 swerve，标清 MuJoCo 接触求解归属。迁移示例、测试和导入，跑独立库检查，复核未公开底层句柄。
3. [x] FR-8　移出赛季选择，拆分 Practice 与 PracticeStart，清除通用几何中的练习场分支，更新建场、摆位与场景调用。复核四图和两个阻挡变体。
4. [x] FR-5、6　迁移 combata 包、服务与测试，拆出 WorldAssembly，明确 PhysicsLoop 和 WorldOptions 归属。先解除传感器对日志的依赖，集中车身和车轮记录。
5. [x] FR-6、7　按厂商拆分配电和相机。电机只采一次，拆出 PowerLog。混装由 InstalledCameras 负责，CameraLog 消费安装与曝光。分别验证正常、失败和关闭。
6. [x] FR-5–10　清理旧包和导航，执行构建、Zed、整车与隔离验证。按[对照表](research.md)逐项核查最终文件和保留原因。记录新增 public 成员及调用者，核实无包循环。将证据、首次失败与未验项写进 report.md，回填当前确认和任务状态。

## r4–r5 已完成任务

1. [x] FR-3、4　记录基线的 Gradle 源码归属和 Zed 语言服务的导入情况。使用同一仓库根、Wrapper 和 JDK 25，区分原有诊断与新增问题。
2. [x] FR-1　将 `simulation/wpilib2027/org/frcsim/wpilib/` 下的 `phoenix`、`power`、`vision` 直接移到 `simulation/devices/`，按子目录改包名。`MotorDirectionTest` 和 `PhoenixSwerveTest` 移到 `src/test/java/phoenix/`，保持同包。
3. [x] FR-2　将 `simulation/src/course/java/org/frcsim/course/` 的两个入口移到 `simulation/fields/layout/`。四个场地目录中的五个 Java 文件提到各自地图目录，移除路径中的 `java/org/frcsim/course/`。按 [14 处可见性清单](spec.md#场地拆包的实际代价)调整，保持所有资产路径、数值和方法体不变。
4. [x] FR-1–3　同步调用方。按基线，车型 10 个文件、普通测试 12 个文件（含两项同包测试）、整车场景 6 个文件引用旧包。仅调整包名、导入和相应格式。同步 [Gradle 源码根](../../gradle/simtest.gradle)中 `simadapter` 和 `course` 的 `java.srcDirs`，分别仅列 `simulation/devices` 和 `simulation/fields`。在 [Spotless](../../build.gradle) 将设备匹配路径改为 `simulation/devices/**/*.java`。保留 `scripts/sim/wpilib2027`、`simhardware`、`processResources` 与全部依赖关系。
5. [x] FR-3、4　先编译各组源码并按用户调整后的范围验收 Zed 的首次导入、重载及跳转。禁止通过在本机手工标记源码目录、修改包前缀或关闭检查来通过验收。
6. [x] FR-3　更新[根导航](../../AGENTS.md)、[仿真 README](../../simulation/README.md)、[练习场 README](../../simulation/fields/practice/README.md)、[CTRE 接入](../../docs/guidance/ctre-integration.md)、[视觉规则](../../src/main/java/frc/robot/subsystems/vision/AGENTS.md)和[场地资产来源](../../dashboards/advantagescope/assets/Field3d_6766TrainingV3/SOURCE.md)。原 r9 [方案](../20261221-frc-simulation/plan.md)和[报告](../20261221-frc-simulation/report.md)中的失效链接固定到[当时版本](https://github.com/yuhao1118/frc-2027/tree/f994f93484612411c4ef3bc5ace1802474fb1492/simulation/wpilib2027/org/frcsim/wpilib/)，保留历史结论。
7. [x] FR-1–4　执行构建、整车场景和目录走读。核对 diff 和新增文件，将各编辑器结果、普通测试、SIM 截图和未验项分别回填 [spec.md](spec.md#5-最终结果)。

- [x] r5 已确认。把独立库移入 `simulation/core`，同步设置、构建产物和引用。调整驾驶站包路径。
