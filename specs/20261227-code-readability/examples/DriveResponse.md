# 哪些功能要随车，哪些留在仿真

[回到评审](../spec.md#评审范围与验收) · [改后目录](../plan.md#文件预算和命名) · [菜单筛选](TunableDouble.md#回放怎样恢复菜单) · [验收](../test-plan.md#实车调试) · r10 已批准

**判断依据是这项功能实际读取什么、由谁发令。** 用实测位姿、传感器、正式 Drive 接口完成的任务，应让两台车和 SIM 共用。场地、硬件与故障检查仍在各自负责的地方。仿真摆位、假传感器和自动操作驾驶站不随车。实车结果另列，程序中没有“已做实车验证”开关。

## 这次发现什么

| 功能 | 现在在哪里被限制 | 拟议处理 |
| --- | --- | --- |
| 实时寻路、Back、三桩 | [实车包排除](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/build.gradle#L233)、[不读图](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/field/FieldAssembly.java#L186)、[不读编辑点](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/pathloader/ChoreoPathLoader.java#L63)、[不开搜索](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/pathplanning/RoutePlanner.java#L188)、[回放删菜单](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/Robot.java#L63) | 落实 [r9 共用路径](TunableDouble.md#实车与仿真共用一条路径)。实车按构建选图，校验通过才绑定 Back。原始候选和实测都在主线程复核 |
| 小场地短程 | [FieldAssembly:65–67](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/field/FieldAssembly.java#L65) 只认 SIM 标志。实车即使装对四个标签也只会选完整场 | 使用同一图和已有短程定义，部署时选短程，单点与 Back 共用。仿真初态不进实车 |
| 定角、前进、后退 | [build.gradle:234、244](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/build.gradle#L234) 排除命令、菜单及其源码。[Robot:60–70](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/Robot.java#L60) 回放再按来源移除 | 取消这两处裁剪。保留实际走廊、闭环反馈与退出条件。复用原三个 Utility |
| 调反馈 | [CourseTuningInputs:33–50](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/opmode/utility/CourseTuningInputs.java#L33) 原来已支持 6766 A 和 SIM，但排除 12429 B | 按[删除清单](TunableDouble.md#删除哪些文件改哪几行调用)撤旧协议与车型名单。两车同一三桩，现场决定改动组合。保持电机参数、轮速和加速度边界 |
| 有效轮径 | [实车卡](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/docs/guidance/calibration.md#L31)和 [Skill](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/.agents/skills/frc-calibrate/SKILL.md#L31)仍要求只查旧记录。原 [WheelRadiusOpMode](../../../src/main/java/frc/robot/opmode/utility/WheelRadiusOpMode.java) 与命令已经随车 | 只改操作说明。先前担忧的[途中丢样](../../20261225-navigation-followup/report.md#L47)已有发令前检查与桌面回归。继续标明没有本车运动证据，遵守现场授权和停测条件 |

[原决定](../../20261225-navigation-followup/spec.md#L19)把短程与新增调车动作暂留 SIM，也把未核准的电机电流列为待办。前两项已有可在真实输入下工作的命令。电流模式仍需要本车硬件依据。固定路线与专用试调按[产品范围](../test-plan.md#固定路线退役清单)退出，不再为它们补实车入口。

## 三项响应怎样进入实车

### 从驾驶站一直读到停车

1. [ResponseOpModes](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/opmode/utility/ResponseOpModes.java#L24) 的 `SteerResponse / DriveResponseForward / DriveResponseReverse` 分别选择 `STEER / FORWARD / REVERSE`。沿用 `start → super.start → schedule(new DriveResponse(...))`。一次只跑所选动作。八项电压 SysId 和轮径仍各自独立。
2. [RobotContainer.navigationGrid](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/RobotContainer.java#L239) 从装配取同一个 `FieldAssembly.Grid`。传给命令的还有 Drive、PoseState 和时钟。响应无需寻路，也不依赖规划器线程的结果。
3. [DriveResponse.run](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/commands/drive/DriveResponse.java#L61) 取真实估计起点 → 查精定位和停稳 → `hasClearCorridor` → 循环 `step → yield`。入口不重置位姿。无图、场地不适用、走廊不通或车还在动返回 `NOT_READY`。
4. [step](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/commands/drive/DriveResponse.java#L100) 先验时间、定位与 [八台电机反馈](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/subsystems/drive/DriveIO.java#L103)，再验相对起点的偏航和位置。配置、数组和新鲜度从首拍检查，0.10 s 后还要匹配实际控制模式。通过后才进入定角或直行。
5. 定角走 `runAngleSequence → drive.pointModules`，直行走 `driveStraight → drive.runVelocity`。[onExit](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/commands/drive/DriveResponse.java#L182) 停车，取消再写 `CANCELLED`。保留 `Response/Test / Start / Elapsed / Result` 和实测反馈。

| 看哪一个动作 | 继续保留的原始条件 |
| --- | --- |
| 定角 | 依次 0、15、−15、0、60、0、−60、0°，位移不超过 0.10 m，各步到位且停稳 0.15 s，12 s 超时 |
| 前进或后退 | 起步坐标系检查中线与两侧 0.15 m，行程 2 m，向前预留 0.35 m，反向预留 0.15 m。请求至多 1 m/s，横偏、倒滑、越程、实测速度与角速率继续拦截，8 s 超时 |
| 都要查 | 车头偏离起始角超过 8°、当前栅格不可行、丢定位、控制模式不符或反馈陈旧时不发下一拍目标 |

**改动落点。** 保留 `build.gradle:240–248` 的部署备份和测试源码排除。去掉 234 行两个响应类通配符和 244 行两份源码排除。235–239、243 行旧练习排除随菜单迁移撤去。更新 `ResponseOpModes.java:1`、`DriveResponse.java:1` 的过期说明。`Robot.java:11、49–70` 去掉响应导入和来源分支。真实控制方法不加平台判断。

### 菜单与实际启动分开看

| 场地 | 实车与 SIM 的 Utility | 实际启动检查 |
| --- | --- | --- |
| 完整练习图 | 14 = 轮径 1 + SysId 8 + 响应 3 + 单点 1 + 三桩 1 | 三桩另需编辑点。响应按起点与走廊判断 |
| 练习图短程、年度场 | 13，均去掉三桩 | 单点与 Back 取本场目标。响应仍可见，现有 [matches(layout)](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/field/FieldAssembly.java#L316) 要求就绪、同布局、空课程，故在发令前拒绝 |

保留[原场地菜单行为](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/simtest/java/frc/robot/course/PathfindScenarios.java#L75)，避免再按平台维护菜单。两端都是 0 项 Auto、1 项 Teleop。REPLAY 从 `Field/Schema、LayoutId、Course` 还原场地，按[同一条件](TunableDouble.md#回放怎样恢复菜单)筛三桩。`RealMetadata/RobotMode` 只作诊断。无需在开局记录中增加源平台。

## 短程怎样选择

[场地文件](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/resources/frc/robot/field/practice.properties#L8)已有 `shortGoal=9.9 3.1 -45` 和 `shortTags=3 4 11 12`。[FieldDefinition](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/field/FieldDefinition.java#L82)已有局部标签、目标和布局校验。只补上实车选择这一段。

我建议在 [field.properties](../../../src/main/navigation/field.properties) 里加一个可空的 `robotCourse`。保留 `world=practice` 和空值作为默认。现场准备短程包时选 `robotCourse=pathfind-short`，恢复完整场时清空。这样不必加新菜单、第二种构建或实时改地图的通道。

```properties
world=practice
robotCourse=pathfind-short
```

[build.gradle:14–50](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/build.gradle#L14) 在 `deploymentMap` 后从同一份配置读取。只接受现有的练习场短程组合，拼错或给年度场选择短程在构建时清楚地报错。

```groovy
def robotCourse = fieldSettings.getProperty('robotCourse', '')
if (robotCourse && (defaultWorld != 'practice' || robotCourse != 'pathfind-short')) {
    throw new GradleException("场地 $defaultWorld 不支持课程 $robotCourse")
}
// stageDeploy 调用
stageNavigation(delegate, deploymentMap, robotCourse == 'pathfind-short')
// stageSimDeploy 调用
stageNavigation(delegate, simMap, project.findProperty('course') == 'pathfind-short')
```

[stageSimDeploy](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/gradle/simtest.gradle#L124) 仍只读本次仿真选项。两端同用 `stageNavigation`，短程与年度的导航资源只取所选图和许可，完整练习图再带三桩编辑文件。构建缓存、部署和 jar 备份同步核对。部署机可能有旧文件，选择仍以装配为准。

[FieldConstants:12–25](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/field/FieldConstants.java#L12) 将 `defaultField()` 的读取改为一次静态初始化，沿用缺文件、缺 world 及 IO 错误处理。原 `return world` 改为给 `DEFAULT_FIELD` 和 `ROBOT_COURSE` 两个常量赋值。后者读 `settings.getProperty("robotCourse", "")`。无新类。

```java
// FieldAssembly，替换原来 mode == Mode.SIM && ... 的短程判断。
public static boolean selectedShortCourse(Mode mode) {
  if (mode == Mode.REPLAY) return false;
  if (mode == Mode.SIM) return SHORT_COURSE.equals(System.getProperty("frc.sim.course"));
  return SHORT_COURSE.equals(FieldConstants.ROBOT_COURSE);
}
```

`selectedLayout → selectedShortCourse → start → Logger.processInputs("Field", inputs) → FieldDefinition.forLayout → loadGrid → grid.goal() → RouteGoal.toPose`。同一装配结果供定位、单点 Utility 和 Back。REPLAY 上面的 false 只表示没有本地选择，`processInputs` 先恢复原版式 2 或 3，再构造场地。真实起点来自 PoseState。桌面 `-Pcourse=pathfind-short`、摆位、物理模型、标签仿真仍由原仿真入口提供。短程不会把远目标变成 Nearby。

## 哪些不能随手删

| 代码与原验证 | 查到的用途 | 这次留下什么 |
| --- | --- | --- |
| [Constants](../../../src/main/java/frc/robot/Constants.java)、[Robot](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/Robot.java#L109)、[RobotContainer](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/RobotContainer.java#L165)、[ControlsAssembly](../../../src/main/java/frc/robot/controls/ControlsAssembly.java) | 按代号装配设备，日志输出、手柄与回放各有来源 | 保留启动时的 A/B 选择、真实硬件权限、REPLAY 空 IO、SIM 借出设备端。不开第二套控制链 |
| [DriveConfig:145、188–245](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/subsystems/drive/DriveConfig.java#L188) 与 [DriveControlTest:129–176](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/subsystems/drive/DriveControlTest.java#L129) | A 行走轴已有已知电机分支。B 和转向轴缺本车确认，电流也需对应轴的 A 单位增益、峰值、版本与审批 | 保留默认电压、模式与设备能力检查、FOC 许可、实际电流和限流保护。不得用 SIM 的 KrakenX60 或模拟输出覆盖参数给实车补证 |
| [DriveAssembly:36–76](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/subsystems/drive/DriveAssembly.java#L36)、`DriveIOCombatA/B、DriveIOSim、DriveIOPhoenix` | 真实硬件、模拟设备和轴耦合不同 | 只让模拟件解耦，保留[原配对测试](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/subsystems/drive/DriveControlTest.java#L61)。实车标定继续取真实同步样本 |
| [VisionAssembly:51–76](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/subsystems/vision/VisionAssembly.java#L51)、[灯效](../../../src/main/java/frc/robot/subsystems/lights/LightsAssembly.java)、[电梯](../../../src/main/java/frc/robot/subsystems/elevator/ElevatorAssembly.java)、[配电](../../../src/main/java/frc/robot/subsystems/power/PowerAssembly.java) | 选择相机名称与模拟端口、设备 IO 及回放来源 | 仿真画面、真值和端口仅供仿真。保留定位健康、机构互锁和配电保护 |
| [gradle/simtest.gradle](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/gradle/simtest.gradle#L1)、[simulation](../../../simulation/README.md)、[驾驶站脚本](../../../scripts/sim/README.md)、[CI](../../../.github/workflows/ci.yml) | 物理世界、摆位、设备仿真、故障注入、无人驾驶站和场景取证 | 不把这些能力放进实车包。保留场景允许名单、回放与仿真参数互斥、按来源隔离物理真值。旧试调脚本另按 r9 删除 |

## 测试和文档如何收口

| 现有位置 | 撤销或改写 | 仍要验证 |
| --- | --- | --- |
| [FieldGridTest:37–55、174–179](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/field/FieldGridTest.java#L174) | 删除 `realModesAndMissingReplayInputsCannotUseLocalFiles` 中 A/B 禁读本地图的预期，合并进部署图测试。原反例只留 REPLAY 无输入 | A/B 与 SIM 用匹配的部署图成功，错图、缺图拒绝。核短程四标签和目标，年度不混入练习资源 |
| [RoutePlannerTest:499–520](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/pathplanning/RoutePlannerTest.java#L499) | 去掉两车不能创建规划器的断言及依赖 SIM 最先创建线程的计数。随装配迁移调用 | 隔离子进程中，空图和纯回放不创建线程。按 A、B、SIM 各用假 IO 加载正确资源，重复装配仍只有一个搜索线程。核实际绕障候选 |
| [CourseTuningTest:139–154](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/test/java/frc/robot/opmode/utility/CourseTuningTest.java#L139) 和[旧试调场景](TunableDouble.md#删除哪些文件改哪几行调用) | 车型白名单、单项、档位、范围、回执测试随专用文件删，不迁入新名字 | 原有菜单、命令和跟随测试核任意一项或两项、无效输入、实际值、取消和回退 |
| [FieldStartupTest](../../../src/test/java/frc/robot/field/FieldStartupTest.java)、[菜单场景](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/simtest/java/frc/robot/course/PathfindScenarios.java#L75) | 不加 r9 所拟来源键和测试。菜单去旧 ID，按场地核数量与完整 ID | 保留原 2/3 版场地恢复、错误记录、切换重启、实际调度。三项响应没有单独的实车禁用测试文件 |
| [DriveResponseTest](../../../src/test/java/frc/robot/commands/drive/DriveResponseTest.java)、[CalibrationChecks](../../../src/simtest/java/frc/robot/drive/CalibrationChecks.java)、[DriveScenario](../../../src/simtest/java/frc/robot/drive/DriveScenario.java) | 保留原故障测试及三项响应、两项 SysId 取消的整车验证。沿用起步反例核短程和年度拒绝 | 反馈过期、控制模式、方向、走廊、停稳、丢定位、取消、超时和资源释放，不能因改打包弱化 |
| [WheelRadiusCalibration](../../../src/main/java/frc/robot/commands/drive/WheelRadiusCalibration.java)、[原回归](../../../src/test/java/frc/robot/commands/drive/WheelRadiusCalibrationTest.java) | 代码和测试不改 | 首拍、中途和末拍样本错时或缺失时不发新请求、停车并清空半径。仿真转数不作实测标定，结果不自动写回 |

**说明跟着入口改。** [部署说明:23–29](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/deploy/README.md#L23)写明实车支持和短程选法。 [calibration:29–31、60–66、101、154](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/docs/guidance/calibration.md#L29)、[drive-validation:5、34–41](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/docs/guidance/drive-validation.md#L5)、[底盘规则:53](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/subsystems/drive/AGENTS.md#L53)、[调参:32、51](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/docs/guidance/tuning.md#L32)和 [frc-calibrate:23–31](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/.agents/skills/frc-calibrate/SKILL.md#L23) 移除只许桌面、只准查旧轮径记录、仅 A 车、固定档位、一次一轴等过期要求。单变量比较仍可作分析方法，不能成为三桩启动门槛。保留单个响应动作、硬件标定与实车操作授权的原边界。[日志:119、202](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/docs/reference/logging.md#L119) 同步更正轮径和 MapFile 的来源。其余引用见[总清单](../test-plan.md#测试和文档目录对照)。

**核查范围。** 按当前基线 `git ls-files` 枚举 689 个受版本控制的路径。对 577 个文本候选检索模式常量、平台判断、系统属性、类排除、菜单移除、测试断言和中英文说明，97 份 PNG、14 份 GLB 和 Gradle Wrapper JAR 只核路径和用途。另核 109 个生产 Java 文件的装配与调用位置、61 个测试及 32 个整车 Java 文件中的相关断言，检查构建、CI、脚本、Skill 与历史决策。找到的实车排除已列在上表。此处是静态审查，不能替代[构建、回放与现场验收](../test-plan.md#实车调试)。
