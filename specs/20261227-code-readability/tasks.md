# 实施与复查顺序

Full r10 已获用户批准。[实车与仿真共用寻路](examples/TunableDouble.md#实车与仿真共用一条路径)属于本次设计范围。授权实施、验收和推送 PR，不合入 main，不部署或操作实车。勾选代表完成相应工作与核查，失败、复测和未覆盖范围见[验收报告](report.md)。

## 1　先拿到能比较的证据

- [x] FR-1、2、5、7　区分拟议的 r10 目录与仓库现状。记录[目录与走读题](test-plan.md#场边走读)的基线、真实调用方、菜单、资源、场景清单、方法长度和回跳次数。
- [x] FR-3、4、8　跑当前桌面单点、三桩、三门交接、拒绝、取消、配电。记录原始输入、默认增益、参考、门限与停车，区分固定样本专有与独立断言。
- [x] FR-5、8　原三桩沿用同进程停用、重新精定位、独立启动与取消检查。先核对可比起点、供电和门序，不靠定位复位或筛掉失败记录证明收益。
- [x] FR-9　核对[实车限制清单](examples/DriveResponse.md)。按部署打包、输入、启动和故障逐项追，分开记录人为排除、硬件能力和仿真工具。

## 2　把赛季输入移出算法库

- [x] FR-2、3、7　按[完整目录](plan.md#文件预算和命名)迁移公开输入。用现有 Grid 实现只读查询，装配传入物理限制和标称增益。`PathfindingAssembly` 和 `RobotContainer` 一起放在机器人侧。`pathplanning/execution` 只接收通用数据，原三包不反向引用。校验两车和 SIM 都有部署图、原图比对、单实例搜索与预热，REPLAY 只恢复。
- [x] FR-3、7　保留通用 Choreo v3 编辑点与原始输入，由装配直接构造单点。`opmode/utility/pathfinding/ThreePostGoal` 只给三桩附加禁行几何、切向和约束。单点 Utility 与 Back 共享目标。预览不读盘、不决定反馈、不重置。
- [x] FR-1–3、7　迁移 [RoutePlanner](examples/RoutePlanner.md) 与[定时算法](examples/TrajectoryGenerator.md)。按单次请求、单次刷新、逐门连接、全部预检、只交第一段与放行后重算复核。保留 N+1 窗口和 1 s / 14 s 计时。复用现有案例比对[非零原点](test-plan.md#把同一张地图平移一次)下的候选、提示格、穿障、负坐标和速度。原生搜索仍用原图。
- [x] FR-1–4、7　用 [TrajectorySegment 与跟随](examples/GatedTrajectoryFollower.md)交回同一拍的参考、速度、状态和事件。检查与日志只读同一份采样。核时间、每门方向、末门动作失败、六圈、组合轮速和制动。从[唯一命令](examples/PathfindToPose.md)一路读到本次停车、动作、撤回和取消。保持两个对位命令与根图原顺序。
- [x] FR-1、3、4、7　依次核[动作和许可](examples/GateActions.md)、[当拍检查和记录](examples/MotionChecks.md)与[修改落点](plan.md#执行包该不该知道机器人)。保留方向、停稳、失败拦截、替换不误撤、重启清理。按一处速度、一处执行循环和命令预算复查。

## 3　保留两个训练入口，撤掉专用协议

- [x] FR-1、2、4–6　把单点、三桩合并到 [PathfindingOpModes](examples/PathfindingOpModes.md)。根图归基类，Drive 归唯一命令。寻路只按场地筛选，三项响应随两端打包，回放只用原场地记录，核作用域、裁剪、旧 ID、空 Auto 和 Back。同步 `Pathfinding/Source` 与两个场景名。
- [x] FR-6、8　在 [ThreePost](examples/TunableDouble.md#从启动到采用) 直接注册、读回并释放两个 ROBUST 数值。只在启动记录原始值、校验有限正数、取一次。撤去相对默认值范围、档位及只改一项的限制。跟随时记实际值。标称计算与安全上限不动，运行期间不换参数。
- [x] FR-4、5、8　用[原场景和日志](test-plan.md#试调验收)检查两项同改、单项与分批写入、数值溢出、回默认、坏值、冲突、重选、等路中取消与同版 REPLAY。核对是否真正跟随、是否停车，区分启动值与实际值。
- [x] FR-4–6　迁移[依赖固定路线的独立场景](test-plan.md#借用了固定轨迹的验收)。复核视觉、跨禁用电池、同一 Utility 重启和预览切换。将有价值的固定夹具断言放回现有测试。
- [x] FR-5、6、8　同一可构建的切换中删除固定登记、跟随器、四份解算资产、旧图和 [8 份专用文件](examples/TunableDouble.md#删除哪些文件改哪几行调用)。撤掉 6 个固定与 5 个试调场景。查无旧协议调用、菜单重定向和多余超时。独立调车和通用 NT、日志工具保留。
- [x] FR-3、4、6、8、9　同步修改部署 Sync、jar 校验图、入口与备份。按实车模式、完整练习、短程和年度场地复查地图、Back、单点、三桩与 NT。把两处按模式否定实车的断言改为按地图、搜索和回放输入判断。现场结果单独记录。
- [x] FR-5、9　按[部署配置](examples/DriveResponse.md#短程怎样选择)接入 `robotCourse`。核场地原输入、标签和目标，不移植模拟摆位。去掉响应类及源码排除，复查三个入口和装配的 Grid。原响应、轮径、设备能力与故障测试继续跑。

## 4　复查与交付

- [x] FR-4　只将 [PowerManager.evaluate](examples/PowerManager.md) 改名为 `updateProtection`，不重排判断。用原测试核电压、电流、恢复和发布时点。
- [x] FR-2、5–9　按[测试和文档清单](test-plan.md#测试和文档目录对照)同步根规则中 LocalADStar 的适用范围、响应、轮径、两项同改、模块规则、日志、Skill、布局和使用步骤。用改门速、改反馈、换地图、增目标、独立轮径和读旧日志反查入口。
- [x] FR-1–9　按[运行验证](test-plan.md#获批后的运行顺序)核编译方向、30 项登记、菜单、打包、普通测试、SIM 和同版回放。复查 10 ms 周期、同步峰值和所有失效停车，独立报告平台与硬件空白。
- [x] FR-1–9　执行[设计自查](../../docs/guidance/software-design.md)和[合入前复核](../../docs/guidance/git-workflow.md#合入前复核)，记录实际文件长度、差异、静态走读、未做的队员试读、失败与复测，在 report.md 附当次 AdvantageScope 截图。旧报告保留原版本事实。

## 排版复查

- [x] FR-1、2　按[代码风格](../../docs/guidance/code-style.md#格式与-lint)展开全仓手写控制流，按步骤分段。扫描 259 份手写 Java，调整 225 份。保留生成文件和原有逻辑。
- [x] `./gradlew spotlessCheck --rerun-tasks` 通过。忽略单语句控制体外的花括号后，Java 语法树一致。三个 C 实现的未优化 LLVM 中间代码和四份 Gradle 脚本的字节码指令分别与改前一致。

## 注释复查

- [x] FR-1、2　从改门速、查对位、调反馈和读日志等操作回看全仓手写源码。给 51 份 Java 和 2 份 C 补充或校正说明，重点解释时序、约束和测试预期值的来由。方法名已说清的操作不逐行注解。
- [x] 源码差异只有独占一行的注释和空行。259 份手写 Java 的语法树、3 份 C 的未优化 LLVM 中间代码与上次排版后的版本一致。`./gradlew spotlessCheck --rerun-tasks` 通过。

## 同进程重启复查

- [x] FR-5、8　逐拍检查开发和验收期间全部 6 份默认 `restart`，分开统计第一趟中止、第二趟启动与完成。NT 试写另计。结果见[同进程三桩重启对照](report.md#同进程三桩重启对照)。
- [x] 用 `main` 的原三桩 Auto 做对照。两边均在练习场用蓝方、起点 (1.20, 4.00, 0°)、种子 6766、标称 AGM 电池、抓地系数 1、磨损 0，平移与航向增益均为 5。关闭视频流仍保留视觉测量。

### 怎样复现对照

原版 [restart](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/simtest/java/frc/robot/SimScenario.java#L283-L290) 跑固定穿桩。仅在独立的 `a7a0a66` 工作区改 `src/simtest` 的五份文件，生产代码、场地、物理模型和保护不动。

1. 在 [pathfind-three-post](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/simtest/java/frc/robot/SimScenario.java#L168-L171) 接入本版的[重启步骤](../../src/simtest/java/frc/robot/course/PathfindScenarios.java#L136-L181)。仍选 Auto 下的 `practice-three-post`，用 `STANDARD` 和显式起点，避开原版 `RESTART` 的固定摆位。归位复用原版 `AutoScenarios.returnTo`。
2. 依次检查[中断](../../src/simtest/java/frc/robot/course/PathfindChecks.java#L191)、[归位](../../src/simtest/java/frc/robot/drive/ArenaChecks.java#L180)和[第二趟](../../src/simtest/java/frc/robot/course/PathfindChecks.java#L64)，沿用 [PathClearance](../../src/simtest/java/frc/robot/course/PathClearance.java) 的净距判据。对应替换模式、场景名与原版常量引用。原版没有逐拍增益字段，改查 [Drive 的两个常量](https://github.com/yuhao1118/frc-2027/blob/a7a0a6609a04760364749cac9036651dc435ed0f/src/main/java/frc/robot/subsystems/drive/Drive.java#L31-L32)。本版按跟随帧核对两项实际值。

```sh
# 原版要先临时接入上述步骤。直接运行原版命令只会跑一趟。
./gradlew --offline --max-workers=2 --console=plain simAcceptance \
  -PsimWorld=practice -Pscenario=pathfind-three-post \
  -Dfrc.sim.pose=1.20,4.00,0 -Dfrc.sim.vision.streams=false

# 本版用现成的三桩重启场景，复查时直接读已有日志。
./gradlew simAcceptance -PsimWorld=practice -Pscenario=restart -Dfrc.sim.vision.streams=false
```

临时改动与源日志只留本机。复查对比了 `DriveIOPhoenix`、`DriveIOSim`、`DrivePoseEstimator`、`FieldPoseConfirmation`、`PoseState`、`PhoenixSwerve` 和 `PhysicsLoop`。原版与本版含嵌套类型共 23 个类的 `javap -p -c` 输出相同。这个检查只覆盖上述类的指令，不能证明运行时调度相同。
