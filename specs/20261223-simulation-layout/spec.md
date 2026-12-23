# 仿真目录与职责 · Full Spec

2026-12-23 · **r6 已实施，待审阅** · 基线为 [PR #21 的 r5](https://github.com/yuhao1118/frc-2027/tree/757d7b72f7af21c55bfebe6cdc02e4ffc914ad18/simulation)。沿用同一任务。下方保留 r1–r5 的决策、验收与局限，实施以 r6 为准。

[完整目录与改名表](plan.md) · [两版旧提案逐项对照](research.md) · [任务](tasks.md) · [验收](test-plan.md) · [修订记录](#4-修订记录)

## r6 要解决什么

队员要改一个桩、一台相机或一个轮胎参数，应该从文件名找到唯一负责的地方。r5 解决了 Gradle 和 Zed 的目录归属，车型的 13 个 Java 文件仍沿用旧名，物理包的 12 个文件只移动了路径。例如模拟相机还得调用日志类才能拿到车身姿态。

这次把 r9 讨论过的装配、运行、日志、厂商、场地和底盘模型放在一张图里处理。按[设计](plan.md)调整桌面 Java 类型和职责，更新调用方、服务声明、测试与导航。各项都要在同一个 PR 里对照实物复核。

| ID | 想改什么 | 交付标准 |
| --- | --- | --- |
| FR-5 | 换一台车或换电机 | 车型入口只协调装配、读入与关闭。世界创建、安装和接线各有入口。SIM 只发现一个服务，失败与关闭都释放本次资源 |
| FR-6 | 查车轮或相机观测 | 姿态从同一批物理状态得到。设备、世界、安装代码不读日志类。轮组字段集中在 ChassisLog，光学与电池日志各有归属。日志键、单位、顺序、频率和有效性规则不变 |
| FR-7 | 接入不同品牌的设备 | CTRE、WPILib、PhotonVision、Limelight 按 SDK 分包。电流每批只采一次，供电能恢复，混装相机保留各自曝光与清理行为 |
| FR-8 | 改练习场或摆车点 | 通用几何不导入任何地图。练习场独立建场，摆位与实体分开。四图、软桩、直坡、封路和手动覆盖行为不变 |
| FR-9 | 改轮胎或接触求解 | 纯底盘规格和胎力计算独立，求解器的内部数据仍封装在 physics。保持 JNI、数值与步进顺序。保留有模板用途的硬限位 |
| FR-10 | 导入、构建、复用 | 延续 r5 源码根与 Zed 检查，更新跳转目标。复核正式 jar、测试、示例、文档和逐项差异，不留旧类副本或转发空壳 |

**范围与代价。** 设备、车型、场地及两个独立库类型的 Java 导入名将改变。仓库内一起迁移，外部源码用户需要改导入后重新编译。保留现有 Gradle 任务、场地资源、命令、车名和全部观测契约。比赛控制、传感器读端、REPLAY、自动路线、物理参数和解算、三维资产均不改。不恢复防守、独立判分及原地重启，不加入轮组动画。后两类功能取舍及 IDE 已知问题见[逐项核对](research.md)。

**确认范围。** 本轮跨包拆职责，r5 的“只改 import”和“设备与场地各 7 类”仅为历史记录。r6 以新目录、调用方向和等价行为验收。[本次验收与两次场景复测](report.md)单独记录。下方历史截图只证明 r5。

---

## 历史基线 · Lite r1–r5

## r5 补充方案

用户已明确只验收本机已有的 Zed，跳过 VS Code 和 IntelliJ IDEA。用户已确认补充以下两项。

1. 让独立库只拥有自己的文件。把原有 `simulation/src` 中剩下的物理库、测试、示例与 `build.gradle`、`CMakeLists.txt` 一起移到 `simulation/core/`。在 `settings.gradle` 指明 `:simulation` 的项目目录。这样根工程拥有的 `devices`、`fields`、`robots` 与独立库平级，Zed 不再需要在两个项目之间猜文件归属。保留任务名和 JNI 符号，更新格式、构建产物位置、CI 取证与导航。
2. 让驾驶站的 `package sim` 对应真实目录。在 `scripts/sim/{common,wpilib2027,tests}` 各加一层 `sim/` 放原 Java 文件，不改这些源码根、包名、年度选择和调用方。2026 独立示例不参与本次编译。

对照依据为同一版本 Zed Java 扩展的 JDT LS 1.64.0，基线和 r4 经 Gradle 编译后各有 300 条同样的诊断，294 条来自驾驶站及其调用方，另 6 条来自两套 AutoLog 生成目录。本轮不改生成器。两版各有 3 处跳转失败，涉及相机构造器、赛季标线和模拟硬件接口。r5 目标是 11 处定义跳转全部成功，消除驾驶站包错误，单列遗留的生成目录问题。不增加 IDE 补丁、不关闭检查。

## 1. 需求与边界

**让队员能从目录找到代码，换编辑器也能直接打开同一份工程。** 设备和场地各自有一个独立的 Java 源码根。源码根是计算包名的起点，只有它下面的目录才写进 `package`。例如 `simulation/devices/vision/CameraRig.java` 属于 `vision`。

与 r3 相比，场地多留一层有明确职责的目录。`ArenaLayout.java` 和 `SeasonGeometry.java` 放入 `fields/layout/`。按目录与包名一一对应的约定，直接放在源码根下将没有包名，[Java 不允许其他包导入这些类](https://docs.oracle.com/javase/specs/jls/se25/html/jls-7.html#jls-7.5)。四张地图与 `layout` 并列。设备和场地采用短包名，正式机器人、独立物理库、车型服务、场地资产和自动路线保持原有边界。

基线为 [main 的 f994f93](https://github.com/yuhao1118/frc-2027/tree/f994f93484612411c4ef3bc5ace1802474fb1492)。承接 [r9 目录讨论稿](https://github.com/yuhao1118/frc-2027/blob/a2b740cc91483224e3d6000547e0e36c3e2e101f/specs/20261221-frc-simulation/plan.md#目录讨论稿)，保留[原仿真设计](../20261221-frc-simulation/plan.md)的运行行为。范围限于桌面 Java 文件位置、包声明、引用、必要的包间可见性、构建路径与导航。没有依赖升级、控制改动、模型调整或新的 Gradle 模块。

## 2. 现状与方案

### 完整目标目录和包名

按基线跟踪的 64 个文件列出，含 53 个 Java 文件。连续的单层目录合写。右侧 `package` 只标记本目录内的 Java 文件。省略本机缓存和构建产物。

```text
simulation/
├── core/
│   ├── src/
│   │   ├── example/java/example/                 package example
│   │   │   └── Passage.java
│   │   ├── main/
│   │   │   ├── c/
│   │   │   │   ├── contact.c
│   │   │   │   ├── mujoco_jni.c
│   │   │   │   ├── vehicle.c
│   │   │   │   └── world.h
│   │   │   └── java/org/frcsim/
│   │   │       ├── physics/                      package org.frcsim.physics
│   │   │       │   ├── BrushTire.java
│   │   │       │   ├── ChassisSpec.java
│   │   │       │   ├── Footprint.java
│   │   │       │   ├── HardStopSim.java
│   │   │       │   ├── Mjcf.java
│   │   │       │   ├── Mujoco.java
│   │   │       │   ├── MujocoWorld.java
│   │   │       │   ├── Ramp.java
│   │   │       │   ├── StepClock.java
│   │   │       │   ├── SwerveChassis.java
│   │   │       │   ├── TireContacts.java
│   │   │       │   └── Vector3.java
│   │   │       └── power/                        package org.frcsim.power
│   │   │           ├── Battery.java
│   │   │           └── PowerBus.java
│   │   └── test/java/org/frcsim/
│   │       ├── physics/                          package org.frcsim.physics
│   │       │   ├── BrushTireTest.java
│   │       │   ├── HardStopSimTest.java
│   │       │   ├── MujocoTest.java
│   │       │   ├── MujocoWorldTest.java
│   │       │   ├── PushTest.java
│   │       │   ├── RampGeometryTest.java
│   │       │   ├── RampMotionTest.java
│   │       │   ├── RampRig.java
│   │       │   └── UnderbodyTest.java
│   │       └── power/                            package org.frcsim.power
│   │           ├── BatteryTest.java
│   │           └── PowerBusTest.java
│   ├── CMakeLists.txt
│   └── build.gradle
├── devices/                                      simadapter 源码根
│   ├── phoenix/                                  package phoenix
│   │   ├── PhoenixElevator.java
│   │   ├── PhoenixSignals.java
│   │   └── PhoenixSwerve.java
│   ├── power/                                    package power
│   │   ├── PhoenixLoads.java
│   │   └── PowerPanel.java
│   └── vision/                                   package vision
│       ├── CameraRig.java
│       └── ExposureCamera.java
├── fields/                                       course 源码根
│   ├── crescendo/                                package crescendo
│   │   └── Crescendo.java
│   ├── layout/                                   package layout
│   │   ├── ArenaLayout.java
│   │   └── SeasonGeometry.java
│   ├── practice/                                 package practice
│   │   ├── Course.java
│   │   ├── Obstacles.java
│   │   ├── README.md
│   │   ├── field.svg
│   │   └── practice-v3.json
│   ├── rebuilt/                                  package rebuilt
│   │   └── Rebuilt.java
│   └── reefscape/                                package reefscape
│       └── Reefscape.java
├── robots/combat-a/
│   ├── java/frc/sim/combata/                     package frc.sim.combata
│   │   ├── impact/                               package frc.sim.combata.impact
│   │   │   ├── ImpactCar.java
│   │   │   └── ImpactDrive.java
│   │   ├── Actuators.java
│   │   ├── Cameras.java
│   │   ├── Chassis.java
│   │   ├── ChassisLog.java
│   │   ├── FieldLog.java
│   │   ├── ImpactLog.java
│   │   ├── PhysicsLoop.java
│   │   ├── RobotHardwareSim.java
│   │   ├── VehiclePower.java
│   │   ├── WorldLog.java
│   │   └── WorldOptions.java
│   └── resources/META-INF/services/
│       └── frc.robot.RobotContainer$SimHardware
└── README.md
```

另有两个同包测试随 Phoenix 一起改名，仍放在根工程的测试目录。

```text
src/test/java/phoenix/                            package phoenix
├── MotorDirectionTest.java
└── PhoenixSwerveTest.java
```

### 包名与职责

| 原包名 | 目标包名 | 什么时候打开 |
| --- | --- | --- |
| `org.frcsim.wpilib.phoenix` | `phoenix` | 查电机、舵轮、编码器和陀螺仪模拟信号 |
| `org.frcsim.wpilib.power` | `power` | 查配电面板如何汇总电流、写回电压。电池放电方程仍在 `org.frcsim.power` |
| `org.frcsim.wpilib.vision` | `vision` | 查相机曝光、延迟和发布。具体安装偏差查车型的 `Cameras` |
| `org.frcsim.course` | `layout` | `ArenaLayout` 负责碰撞实体、轮廓与摆车检查。`SeasonGeometry` 选择赛季和通道起点 |
| 同上 | `crescendo`、`reefscape`、`rebuilt` | 改 2024、2025、2026 各自的几何 |
| 同上 | `practice` | 改练习场桩位、起点和坡。`-Pcourse` 只选摆位，轨迹和速度仍查[机器人部署资源](../../src/main/deploy/README.md)和 [PracticeRoutes](../../src/main/java/frc/robot/opmode/auto/PracticeRoutes.java) |

**短包名只用于桌面工程内部。** 它们不单独发布，当前仓库没有与这八个名字重名的包。单段包名更容易和外部代码重名，若未来单独发布这两组类，需要先分配专有命名空间。旧全限定类名会失效，所有调用方一起改。对外复用的物理库按 [Java 包名建议](https://docs.oracle.com/javase/specs/jls/se25/html/jls-6.html#jls-6.1)保留命名空间，避免和其他库重名。`org.frcsim.physics.Mujoco` 也与 [JNI 函数名](../../simulation/core/src/main/c/vehicle.c)关联。车型继续使用 `frc.sim.combata` 和 `frc.sim.combata.impact`，保留 [RobotContainer](../../src/main/java/frc/robot/RobotContainer.java) 在 SIM 下通过 `ServiceLoader` 加载的实现名。

**年份放在有多个实现的地方。** 当前只有一套桌面设备实现，版本查 [GradleRIO](../../build.gradle) 和 [vendordeps](../../vendordeps/)。[驾驶站工具](../../scripts/sim/README.md)同时支持两年，保留 `scripts/sim/wpilib2026` 和 `scripts/sim/wpilib2027`。继续按设备分组，`CameraRig` 同时服务两类相机，`PowerPanel` 同时接触电机与 HAL，按厂商继续拆分会打散同一处的工作。

### 项目导入与源码归属

[Gradle Java 插件](https://docs.gradle.org/current/userguide/java_plugin.html#sec:java_project_layout)默认按源码集区分目录，也允许指定目录。这里保留独立库的标准布局。根工程在[现有构建配置](../../gradle/simtest.gradle)中只改两个源码集的路径，各自独占一个目录。

| 编译单元 | Java 源码根 | 允许使用 |
| --- | --- | --- |
| `simadapter` | `simulation/devices` | 物理库、WPILib、厂商 SDK |
| `course` | `simulation/fields` | 物理库、WPILib。场地无需厂商 SDK |
| `simhardware` | `simulation/robots/combat-a/java` | 本车代码、设备、场地和物理库 |
| `:simulation` 子项目 | `simulation/core/src/{main,test,example}/java` 各自独立 | 物理库不依赖机器人或厂商 SDK |

若把 `devices.vision` 和 `fields.practice` 原样套在这棵树上，两个源码集就要同时登记 `simulation/`。它还包含物理库和车型。用文件过滤可以分开编译，却无法保证 IDE 正确归属。合并源码集又会把厂商依赖带给场地。因此各 Java 源码根互不重叠，不通过路径过滤、符号链接、源码副本或编辑器专用包名前缀解决。

- [IntelliJ IDEA](https://www.jetbrains.com/help/idea/work-with-gradle-projects.html)按源码集建模块，[同一内容根不能同时属于多个模块](https://plugins.jetbrains.com/docs/intellij/module.html)。从根工程同步，避免手工指定源码目录。
- [VS Code](https://code.visualstudio.com/docs/java/java-build) 使用 Gradle for Java 时默认由 Gradle Build Server 导入，检查 Java 项目视图、诊断和跳转。
- [Zed](https://zed.dev/docs/languages/java) 的 Java 扩展使用 JDT LS。按[扩展建议](https://github.com/zed-extensions/java#readme)从包含 `settings.gradle` 的仓库根打开，检查跨源码集跳转。

### 场地拆包的实际代价

`SeasonGeometry` 选择赛季，赛季类在 `ArenaLayout` 上摆放实体。过去七个类同包，拆分后需要精确放开 14 处访问权限。

- `Crescendo`、`Reefscape`、`Rebuilt` 三个类及各自的 `build`、`PASSAGE` 改为 `public`，共 9 处。构造器仍为私有。车型只经 `SeasonGeometry` 选择赛季。
- `ArenaLayout` 公开 `box`、`mark`、`square`、`corner`、`polygon` 供各赛季使用。`perimeter`、`disk`、`circle` 仍留在包内。`Course` 和 `Obstacles` 已经公开。
- `layout` 和三个赛季包之间存在双向引用，具体类按 `SeasonGeometry → 赛季类 → ArenaLayout → 练习场数据` 单向调用。它们在同一个 `course` 源码集里编译。不增加注册表、接口或转发类。

沿用[三队源码对照中的仓库、版本和文件](../20261218-sim-steer-coupling/research.md#其他队伍的做法)。1678、2910 和 254 的接入方式可参考设备边界，不能用来推断本项目三种编辑器的导入表现。

### 验收标准

| ID | 变化 | 必须保持 |
| --- | --- | --- |
| FR-1 | 7 个设备类和 2 个同包测试迁移 | 设备信号、供电、安装和相机行为不变 |
| FR-2 | 7 个场地类迁移，四张地图分别归包 | 几何、摆位、标签、路线和 `-PsimWorld`、`-Pcourse` 不变 |
| FR-3 | 更改构建路径、调用方和导航 | 两个源码集各 7 个文件，无丢失、重复或额外依赖。正式包、SIM 服务、日志与 REPLAY 契约不变 |
| FR-4 | Zed 从仓库根导入，复用原有 Gradle 任务 | 新导入和重载均能完成 11 处跳转，驾驶站及其调用方的包名错误消失。单列 AutoLog 重复诊断 |

## 3. 实施与验证

见[任务清单](tasks.md)与[测试计划](test-plan.md)。保留独立源码集，不改变设备或场地依赖。

## 4. 修订记录

| 版本 | 变化 | 文档 | 确认 |
| --- | --- | --- | --- |
| r1 | 整理 r9 搁置的目录问题，提出 `adapters/java` 和 `fields/common/java` | spec、tasks、test-plan | 未批准，由 r2 续修 |
| r2 | 设备目录改用 `devices`，撤掉额外的 `java` 和场地的 `common`，保留独立源码根 | spec、tasks、test-plan | 未批准，由 r3 续修 |
| r3 | 场地入口直接放到 `fields/`，设备分类直接放到 `devices/`，沿用旧包名 | spec、tasks、test-plan | 用户同意短包名方向，要求更新草案，未批准实施 |
| r4 | 源码根分开，包名与路径对齐，场地入口放到 `fields/layout/`。只验收 VS Code、IntelliJ IDEA、Zed 三种编辑器 | spec、tasks、test-plan | 用户明确批准 r4，重点检查三种编辑器 |
| r5 | 根据 Zed 实测调整独立库目录及驾驶站文件位置 | spec、tasks、test-plan | 用户确认修复两处目录问题 |
| r6 | 补齐 r9 两版目录提案，整理车型、设备、场地与物理库的真实职责，升级 Full | 五份设计文档 | 用户于 2026-12-23 确认“开搞吧”，批准 r6 |

## 5. 最终结果

### r5 验收结果

在 macOS arm64、JDK 25、Gradle 9.4.1 上对照 main 的 `f994f93`。**Zed 的 11 个定义跳转点全部恢复，驾驶站相关的 294 条错误归零。**

| 同一套 JDT LS 1.64.0 检查 | main | r4 | r5 首次导入 | r5 重载 |
| --- | ---: | ---: | ---: | ---: |
| [定义跳转](test-plan.md#2-编辑器验收)成功数 | 8/11 | 8/11 | 11/11 | 11/11 |
| 驾驶站和整车场景的包及引用错误 | 294 | 294 | 0 | 0 |
| 生成类重复诊断 | 6 | 6 | 6 | 6 |

表中统计来自 Zed Java 扩展自带的语言服务，在 Gradle 编译后独立查询。Zed 1.33.0、Java 扩展 6.8.30 的窗口中也逐项用 F12 复核了三处原先失败的调用。相机构造器进入 `ExposureCamera`，重开工作区后，赛季标线进入 `ArenaLayout.mark`，车型硬件接口进入 `RobotContainer.SimHardware`。

**已知限制。** 沿用 r4 的 Zed 索引时，重开窗口后相机构造器仍会跳到 `Object.java`。关闭该测试工作区，备份这次创建的项目专属 JDT LS 缓存并重新导入后恢复，后续重开正常。未修改用户设置。编译后 `build/generated` 与 `bin/generated-sources` 两套目录仍会导致 AutoLog 重复诊断，本次没有修改生成机制。

**构建和范围。** 清理后编译、Spotless、独立库示例、机器人 302 项、物理库 74 项和驾驶站 6 项测试均通过。设备和场地各有 7 个顶层类。正式 jar 不含仿真实现、训练布局和练习轨迹。检查 42 个有文本变化的 Java 文件，排除包、导入、格式及 14 处公开权限后内容一致。比赛程序 Java 没有变化。查电流读数从 `devices/power` 进入，查电池内阻仍看独立库的 `Battery`，自动速度仍由机器人路线决定。

**练习场**　r4 的 `teleop-5939e1a4` 通过。r5 首次运行 `teleop-a14ded74` 在 692365.293 秒活动期丢时 8 ms，样本无效。相同参数复测 `teleop-47768145`，692412.112–692414.292 秒，接管、重按和断连停车断言通过，无活动期丢时。图为 692413.110 秒接管时刻。

![练习场接管](assets/teleop.png)

**2025 场地**　r4 的 `arena-passage-bf516802` 通过。r5 的 `arena-passage-37dc1fc2` 在 692382.642–692386.843 秒完成，车心从 x = 6.700 到 10.514 m，出口 y = 2.499 m，零接触并停车。图为 692386.800 秒的日志实体轮廓，采用 Axes 底图。

![2025 场地通道](assets/passage.png)

日志在本机 `.trae/acceptance/<运行目录>/source.wpilog`。未验 VS Code、IntelliJ IDEA、外部 DS、实车和 REPLAY。
