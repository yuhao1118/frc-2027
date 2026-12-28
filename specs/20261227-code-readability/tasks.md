# 实施与复查顺序

## 简化入口与四层寻路

- [x] 逐个检查 7 个入口文件、14 个寻路文件及命令。核对原生 Tunables、AdvantageKit 模板、6328 和 4481 源码与本仓真实读写方。
- [x] 2026-12-28 用户确认 r18，采用原生单键、同版回放和全车周期、交付时序。
- [x] 删反馈包装、预览计时、候选编号和重复日志。输入、建轨、跟随、执行和验证见[逐文件对照](plan.md#文件预算和命名)。
- [x] 2026-12-28 [本轮实测与截图](report.md)。构建、Spotless、369 项测试通过。26 次 SIM 中 24 次通过，取消首轮失败与负增益拒动单列。全部同版回放，含非默认增益。只更新原草稿，不合并，未操作实车。

## 两项自动各自负责生命周期

- [x] r17 入口修正。删除 `PracticePathfindingOpMode`，两项 Auto 直接继承 `RobotOpMode`。保留根图、练习站检查和退出清理，只有三桩读调参输入并累计预览时间。
- [x] 2026-12-28 [局部复验](report.md#两个-auto-直接继承-robotopmode)。Spotless、17 项测试、8 次整车 SIM 通过，8 份新输入和 5 份改前输入回放一致。核对两份 jar、原生菜单和切出清理。单列 2025 切回 Teleop 后的一拍采样空档。同步入口、代码示例和行数。

## 两项自动共用所有地图

**Full r17 已实施，待复审。** 用户要求合并处理，保留 r16 的其他改造与实测资料。范围见 [FR-20](spec.md#两个-auto-都交给实际地图判定)。

- [x] 2026-12-28 用户批准 r17，同时删方向表并验证。
- [x] 对照四份源地图逐门计算，确认年度图都存在实际禁行门。
- [x] 移除三桩单独的 Goal、菜单裁剪、按场地身份拒绝与条件打包。任务由 OpMode 构造，装配启动时读取一次。`.traj` 唯一维护过程点，去掉地图按点排列的表，仍按几何避障。
- [x] 按[四场判据](test-plan.md#四场同一份三桩)调整当前用例和整车场景，核同版回放、版型、两项练习和独立调车。更新目录、调用示例、部署说明与带图报告。
- [x] 按四个场边问题走读代码。`PathfindToPose` 一处看懂等路、交付、过门、发速、退出。改门速只看 Choreo 区间，改三桩试调看同名 OpMode，新增同类目标可直接给现有命令。仅静态走读，未测新队员阅读时间。
- [x] 本机 370 项、四场菜单与有效包、28 个 SIM 场景、58 份同版回放。保留两次常规失败、三项故障注入和冷启动计数。硬件时序、实际场地与两份 4.x 看板交互未验，见[报告](report.md)。

## 本轮选图

**Full r16 已实施。** 沿用 PR #32 的工作区，使用同版输入验收。保留[r14 证据](report.md)，不合入或操作实车。

- [x] 从两个 Practice Auto、Back 和独立响应追溯地图、编辑点、菜单、构建、仿真与回放。对照现有源图和[八份日志](research.md#完整图能否复用无定位拒绝场景)，区分局部标签、摆位和近点算法。
- [x] 写出[共同选图与交付路径](plan.md#一次选图一次准备)、[目录](plan.md#选图目录)、[场景和测试去向](test-plan.md#选图和验收路线)、[换年边界](plan.md#换年需要改什么)。
- [x] FR-15 读项目锁定的 alpha8 检查器、调度器和命令。在仓库外编译 6 个[最小语法样例](research.md#协程检查器能看见什么)，复核四份 r14 日志。给出[三个循环与恢复检查](examples/PathfindToPose.md)。
- [x] FR-16 对照项目锁定的 PathPlanner 源码，复用四场 8 个输入、三桩 16 段和 11 次实际交付。比对[原图、加厚、搜索提示、门向和查询次数](research.md#原生搜索负责到哪里)。仅在仓库外做离线取证。
- [x] FR-17、18 对照编辑文件、原生 API、[设备与调用方](research.md#底盘哪些值真的会变)和八份日志。列出[四层寻路](plan.md#四层寻路逐文件取舍)、[底盘全链](plan.md#从按键到轮子的整条链)和[删测边界](test-plan.md#减掉哪些测试和断言)。
- [x] FR-19 用户明确只需最新版本可运行。统一取消对旧场地格式、旧日志格式、旧参数、别名和旧菜单 ID 的支持与专用测试，保留四场现行能力和本版输入回放。
- [x] 2026-12-28 用户明确确认 r16，开始实施。重点是选图、保留实测需要的墙角引导、每次只建到下一个停车门、Choreo 保存值、取消 Slot0 比对与对位超时当拍不再发速。
- [x] FR-15 调整 `PathfindToPose` 的三个循环和 `awaitNextCycle`。用 `readAndCheckMotion` 共用恢复逻辑。删除三处方法豁免，按 FR-17 从首拍开始计时，维持交付、过门和停车顺序。按[逐拍验收](test-plan.md#寻路在第几拍发速)复查，先确认命令时序，再对照统一选图的整车结果。
- [x] FR-12、14 调整 `build.gradle`、`gradle/simtest.gradle` 和 `.github/workflows/{ci,extended}.yml`。挪场地资源，保留官方原图、许可、编辑点和正式包裁剪。核有效选择、源备份和各任务依赖。
- [x] FR-12、14、19 收口 `field/`、`Robot`、`RobotContainer` 和使用原 Grid 的调用点，保留开局、真实地图核对与 REPLAY 顺序。只录一份本版场地定义、地图与输入。去除历史版本解析、旧参数报错清单和同名 Utility ID 注入与查找。
- [x] FR-13 修改 `WorldOptions`、`WorldAssembly`、`Practice` 与[现有用例](test-plan.md#测试增删)。核柱前静置条件、四次驾驶站启动、两种练习、四场同名双入口、接管、故障、调参和回放。证据不充分时保留缺口。
- [x] FR-16 按[建段示例](examples/RoutePlanner.md)删原折线预审、定时后再验、预建后段和 `Section`。实测接入与平滑后验线，删除重复检查前核对库节点坐标不变、门向、软桩与末端间隙。预算从首拍算到停稳，过门不重放。
- [x] FR-17 合并 `ExecutionLog`，同步当前 AUTO、Back、菜单、`PathClearance`、计时判据、看板和观测说明。`ChoreoWaypoints` 只读保存数值，核六圈、相邻点和限速。用已有用例替换旧断言。
- [x] FR-18 先核车型、复位、供电、响应三项和轮径输入，再删车型空壳、增益比对与重复对时。同步当前日志、脚本、`subsystems/AGENTS.md`、底盘规则、`ctre-integration.md` 和测试。保留读回限流基线、样本间断、实际信号健康与全部停止出口。
- [x] FR-18 按实际绑定改直接对位、沿线、保向和默认驾驶。删 `Motion / Options / Result` 等无生产选择的协议，响应、轮径和 SysId 直接表达各自控制。核灯效、手动接管、超时当拍停车和 Drive 释放。
- [x] 在 `src/main/deploy/README.md` 维护选图、换场与打包，在 `docs/reference/verification-scenarios.md` 维护整车矩阵，在 `docs/reference/logging.md` 维护本版记录、录制字段和仿真 `Exercise` 取值变化。在 `docs/guidance/drive-validation.md`、`calibration.md` 用统一单点和三桩替换短程试验，保留独立响应、停车外测和现场净空要求。
- [x] 同步 `README.md`、`ARCHITECTURE.md`、`pathplanning/AGENTS.md`、`docs/guidance/{acceptance,development,localization-walkthrough}.md`、`docs/reference/coordinates-config.md`、`simulation/fields/practice/README.md` 及 `dashboards/advantagescope/README.md`、训练场 `SOURCE.md` 中受影响的命令、链接与摆位。练习场选图与年度换图各走读一次。历史 spec 和实测数据不重写。
- [x] 复核实际差异与逐文件行数，运行构建、打包、SIM 与本版新日志回放，核实全部失败，更新本任务报告，交回评审。

## r14 及此前的执行记录

Full r10 已获用户批准，r11 恢复练习入口，r12 精简执行，r13 复查四层与过门事件，r14 按用户选择简化底盘和定位。[实车与仿真共用寻路](examples/TunableDouble.md#从启动到采用)属于本次设计范围。当时授权实施、验收和推送 PR，不合入 main，不部署或操作实车。勾选代表完成相应工作与核查，失败、复测和未覆盖范围见[验收报告](report.md)。

## r14　底盘与定位

- [x] 核对 6328 同版模板、三队做法、设备配置与实际生产调用方。
- [x] 用户批准 r14 方案，删未投用的电流闭环，保留双电压与真实保护。
- [x] 修改 IO、车模、估计、确认、发布及相关测试说明。
- [x] 按[专项验证](test-plan.md#底盘与定位复查)复查两车、故障与定位、调车、整车和回放。

## r13　复查四层和真实调用

- [x] 逐个核对原有 15 个生产文件。优先使用 WPILib、PathPlanner 已有能力，记录保留核心算法的依据。
- [x] 对照本轮起点逐文件列出行数和调用变化，收敛相关测试，保留四场双入口、三桩、重启、取消、拒绝、调参和同版回放证据。

## r12　精简执行和退出

- [x] 查两个生产入口、调度器和日志读取方，删独立原因表、状态映射与取消时倒推按键的分支。保持一个命令、一处速度出口、一处退出停车。
- [x] 对照真实输入检查无效起点、失准、接管、动作、方向和超时。验证两个 Auto、Back、同一进程内重选、调参与同版回放。

## r11　恢复两个 Practice Auto

- [x] FR-1、2、6　恢复两个原生 `@Autonomous` 入口，保留一个执行命令和现有三桩参数。移除临时 Utility 入口，记录 Practice / Real 命名约定。
- [x] FR-4、5　核对完整练习场、短程、年度场地的真实菜单与重连，验证原生启动、站点保护、取消和 Teleop 接管。
- [x] FR-3、5、8　核对单点、三桩、在线调参、同进程重启与同版回放，在报告中附上实际菜单和仿真截图。核对构建、打包和 PR 变更。

## r10 及后续复审记录

[原始任务、结果和复测命令](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/tasks.md)保留了固定路线退役、练习入口、调参协议、实车入口和发布检查的历史。r10 的 Utility 归属已由 r11 修正，详细原因见[两项 Auto](examples/PracticeAuto.md)。r10 采用的 23 个类字节码相同的证据只适用于当时的版本。r14 改了底盘实现，重新核对同一输入。

## 排版复查

- [x] FR-1、2　按[代码风格](../../docs/guidance/code-style.md#格式与-lint)展开全仓手写控制流，按步骤分段。扫描 259 份手写 Java，调整 225 份。保留生成文件和原有逻辑。
- [x] `./gradlew spotlessCheck --rerun-tasks` 通过。忽略单语句控制体外的花括号后，Java 语法树一致。三个 C 实现的未优化 LLVM 中间代码和四份 Gradle 脚本的字节码指令分别与改前一致。

## 注释复查

- [x] FR-1、2　从改门速、查对位、调反馈和读日志等操作回看全仓手写源码。给 51 份 Java 和 2 份 C 补充或校正说明，重点解释时序、约束和测试预期值的来由。方法名已说清的操作不逐行注解。
- [x] 源码差异只有独占一行的注释和空行。259 份手写 Java 的语法树、3 份 C 的未优化 LLVM 中间代码与上次排版后的版本一致。`./gradlew spotlessCheck --rerun-tasks` 通过。

## 同进程重启复查

- [x] 保留 r10 的 3/6 和 main 同设置 2/2，包括失败窗口和原版单趟采样间断。重新核实两边使用的启动模式。
- [x] 原生 Auto 按同样步骤走到第 8 门、取消、人工归位、重新定位与启动。保留 r11、r13、r14 的不同结果，记录下一趟请求号、第一拍门序、故障时刻及原始样本年龄。
- [x] 复核常规倒车的两次失败。对照原版相同场景、一次成对的 JFR 诊断及失败输入在原版的健康计算。结果和边界见[报告](report.md#同进程三桩重启对照)。未修改任何保护阈值。

### 怎样复现对照

1. r14 当时在完整练习场用蓝方、起点 (1.20, 4.00, 0°)、种子 6766、标称 AGM 电池、抓地系数 1、磨损 0、两项增益 5。`./gradlew simAcceptance -PsimWorld=practice -Pscenario=restart -Dfrc.sim.vision.streams=false` 关闭视频流，保留视觉定位。
2. `main` 的同名场景是固定穿桩。历史对照在单独的 `a7a0a66` 工作区给原三桩接入[相同驾驶站步骤](https://github.com/yuhao1118/frc-2027/blob/126cb089d0a79103707beb7f78ad298e2efa43f2/specs/20261227-code-readability/tasks.md#怎样复现对照)，仅临时改 `src/simtest`。只跑原版 `restart` 无法比较。
3. r14 的同输入核查另在独立的 `a7a0a66` 工作区临时给原版 `DrivePoseEstimatorTest` 输入日志。用 `WPILOGReader` 逐帧读取 `LogTable.getSubtable("Drive/State")`，经 `DriveIOInputsAutoLogged.fromLog` 恢复本拍反馈。将表时间戳从纳秒换算为秒作为时钟，运行原来的 `DrivePoseEstimator.update`。逐拍对照 `RobotState/Pose/Healthy`，不接入相机，不由此推断融合位姿、方向或调度时序相同。9 份日志包含重启成功和中断、两次倒车失败和原版倒车。临时夹具不进项目。
4. 同版 REPLAY 走[标准入口](../../docs/guidance/acceptance.md#读日志或回放)。把输出与原记录按时间戳和字段核对，`Scheduler/Events` 内的 JSON 对象按内容比较，保留事件数组原顺序。原版完整菜单及旧 `CourseTuning` 的日志契约已退役，没有跨版兼容承诺。

## r14 交付范围

- [x] 核对 [spec](spec.md)、[逐文件清单](plan.md)、[复查矩阵](test-plan.md)、[调研](research.md)、[带图结果](report.md)与实际源码。原试次与诊断试次分列。
- [x] 仅更新同一草稿 PR，保留失败与实车未验证说明。合入和实车操作不在本次授权内。
