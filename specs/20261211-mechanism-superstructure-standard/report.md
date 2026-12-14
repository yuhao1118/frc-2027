# 验收报告

分支 `refactor/mechanism-superstructure-standard`，基线 `main` `39cc5b6`。spec r6 由用户 2026-12-11 确认「开始实现」；r7 是用户 2026-12-13 两条 review 意见的修订，r8 把复位做成类，r9 让上层流程直接使用 WPILib 的状态机，r10 让每周期怎么动回到机构的基础命令，r11 让复位期间的按键被丢弃，见下面各节。提交按时间顺序如下：

| 提交 | 内容 |
| --- | --- |
| `e6fc3c8` | `lib/motion/MotionTimer` 和电梯的标准查询（r7 起改用 WPILib 的类，见下方两个提交） |
| `6526be0` | 上层流程重组为宿主类、状态表、流程、上下文、数值 |
| `ae9e4e7` | 复位：接口、电梯堵转复位、宿主类接入、仿真 |
| `68dd520` | 机构模板、上层流程模板和文档同步 |
| `0439291` | 修正：读数确认新零点后才报告复位完成 |
| `1d2c01b` | r7：计时改用 WPILib 的 `Debouncer` 和 `Timer`，删除 `MotionTimer` |
| `91887fa` | r7：三份模板和规则文档只写通用的结构 |
| `896b2e9` | r7：spec 六份文档的修订和验证结果 |
| `6a7af6c` | r8：复位的逻辑移进 `LimitReset` 和 `AbsoluteEncoderReset` 两个类，电梯的真实 IO 只做接入 |
| `cabcbed` | r8：模板和规则文档改为复位类的接入写法 |
| `eee4a1d` | r8：spec 的修订和验证结果 |
| `9b6ec91` | 常量归属的规则写进模板说明和规则文档 |
| `a30af71` | `superstructure/AGENTS.md` 不再列出当前机器人的文件 |
| `bcec9fb` | r9：上层流程直接使用 WPILib 的状态机 |
| `226569e` | r9：模板和文档改为根图的写法 |
| `176ce61` | r9：电梯流程移到独立文件 `ElevatorGraph`，`Superstructure` 只保留装配和状态命令的模板 |
| `f233dcd` | r9：根图和流程的模板分开 |
| `2a8547f` | r9：spec 的修订和验证结果 |
| `cb107d0` | r10：电梯提供基础命令，每周期怎么动从根图移回机构 |
| `7da2bd9` | r10：模板和文档改为机构提供基础命令的写法 |
| `be1f39c` | r10：spec 的修订和验证结果 |
| `7128893` | r11：电梯复位完成前收到的请求被丢弃 |
| `22dfd90` | r11：spec 的修订和验证结果 |

## 最终行为

- **机构基础命令（r10）**：电梯用 `Mechanism.run(...)` 提供 `moveTo(米)`、`hold()`、`stop()`。`moveTo` 每个周期推进复位，复位完成后下发目标，停在目标上并稳定后结束；断连、复位超时或运动超时时零输出并停下。到位用 WPILib `Debouncer` 的上升沿去抖，可运动时间用 WPILib `Timer`。上层流程能读的只有 `inFault()`、`isInitialized()`、`positionMeters()`。
- **上层流程**：直接使用 WPILib 的状态机，不为状态另建枚举或映射表（r9）。每条业务流程在自己的文件里写出全部状态和转移（`ElevatorGraph`），`Superstructure.buildRootGraph()` 只做装配，并提供请求入口、停止状态和状态日志。`superstructure/` 有 `Superstructure`、流程 `ElevatorGraph`、上下文 `ElevatorContext`、数值 `SuperstructureConstants` 和 `AGENTS.md`。状态的命令直接用电梯的基础命令：动作状态是 `elevator.moveTo(目标)`，等待请求是 `elevator.hold().until(context::hasPending)`；根图内置停止状态，流程文件声明故障转移（r10）。电梯复位完成前收到的请求直接丢弃，故障锁定期间照常接受（r11）。
- **复位**：复位类在 `lib/hardware/reset/`，共用的接口是 `PositionReset`，两种复位是 `LimitReset`（堵转复位）和 `AbsoluteEncoderReset`（绝对编码器复位）；仿真用的硬限位是 `lib/hardware/simulation/HardStopSim`。判定、计时、读取电流和速度、写入零点、确认读数和超时都写在 `LimitReset` 里，只通过 `PositionReset.Device` 访问设备，不依赖电机厂商；电梯的真实 IO 实现这五个方法并持有一个 `LimitReset`（r8）。复位过程：朝底部限位输出 −1.5 V，定子电流达到 15 A 且速度低于 0.05 m/s 并持续 0.1 秒判定顶住，把底部记为行程下限；读数确认后报告复位完成。复位超过 5 秒报超时。复位由电梯的基础命令每个周期推进，复位完成前不下发目标，复位超时按故障处理（r10）。
- **仿真**：电梯从 0.6 m 开始，转子读数带 0.3 m 零位偏置；复位经过真实 IO 和 CTRE 官方设备仿真完成，堵转电流由官方仿真算出。
- **模板与文档**：三份模板只约束结构，方法名和查询项以电梯为示例，两台车的代号不出现在模板里；`Mechanism.java.template` 写出机构提供基础命令的写法，末尾是带时间的判断示例和有限行程机构可选的复位；上层流程的模板是 `RootGraph.java.template` 和 `Flow.java.template`；相关文档已同步。

## 验证

环境：macOS，JDK 位于 `~/wpilib/2027_alpha5/jdk`。

| 项 | 操作 | 结果 |
| --- | --- | --- |
| 格式 | `./gradlew spotlessCheck` | 通过 |
| 全部测试 | `./gradlew spotlessCheck build`，共两次 | 第一次 117 项中 3 项失败：底盘的 `DriveIOSimTest.nativeAdvanceAndModuleTargetsProduceTracking`，以及 `ElevatorResetTest` 的两项（冷启动时序，见“偏差”第 4 条）。修正后第二次 117 项中 1 项失败：`VisionSimTest.fieldMapShowsModelPoseAndCameraMounts`（场地地图上的相机数量），单独重跑通过；本任务没有改动视觉代码 |
| 复位单元测试 | `ElevatorResetTest`，6 项，走 `ElevatorIOPhoenix` 和官方设备仿真 | 全部通过：从行程中部带零位偏置复位后读数为 0；从顶端、从底部复位的用时；复位后位置控制到达 1.10 m；下不到底时超时；停止输出后超时重新计时 |
| 其它单元测试 | `ElevatorQueriesTest` 3 项、`HardStopSimTest` 3 项、`SuperstructureTest` 7 项、`RobotContainerTest` 9 项 | 全部通过。原有五项根图行为保留，新增“复位完成后才接受请求”“复位超时后新请求重新复位” |
| 结构检查 | 查看 `lib/motion`、`lib/hardware/io`、`lib/hardware/simulation`、`superstructure/` 的文件；在宿主类里搜索业务状态名 | 文件与 spec 3.1、3.2 节一致；宿主类里没有 `MOVE_UPPER`、`MOVE_LOWER`；上下位高度只出现在数值和状态表里 |
| 文档链接 | 检查改动过的 15 份文档里的本地链接 | 全部有效 |
| SIM | 项目外的 harness 启动真实 `Robot`，遥控使能，先不按键，再按十字键上、下 | `RESET_ACCEPTANCE_PASS`。日志显示：读数从 0.90 m 开始（物理 0.6 m 加 0.3 m 零位偏置），以 −1.5 V、−12.2 A 下降；到底后 `Elevator/Initialized` 变为真，读数 0.001 m；等待状态保持 0.30 V、11.4 A；状态依次为 `IDLE`、`MOVE_UPPER`、`IDLE`、`MOVE_LOWER`、`IDLE`，上位 1.101 m，下位 0.186 m |
| REPLAY | `AKIT_LOG_PATH=<源日志> ./gradlew run`，用 `scripts/wpilog_query.py replay-compare` 比对 | 86 对输出中 84 对逐字节一致。`Console` 的差异是时间戳；`Scheduler/Events` 的差异只是 JSON 键的顺序，按内容比较 6 行全部相同。`Superstructure/*`、`Elevator/*` 全部一致 |
| AdvantageScope | 用应用自己的消息接口打开日志并截图 | 3 张截图：复位过程、到达上位、到达下位，见下方路径 |

SIM 的源日志、回放日志、harness 和截图在本地工作区的 `.trae/evidence/mechanism-superstructure-standard/`（该目录不进版本管理；任务分支合入后位于 `main` 的工作区）：

- `advantagescope-reset.png`：光标在 +2.2 秒，电梯正在下降。位置曲线从 0.90 m 降到 0；`Initialized` 条带在约 +3.3 秒由 false 变 true；状态条带在这之后仍是 `IDLE`
- `advantagescope-upper.png`：光标在 +5.9 秒，位置 1.1017 m，状态 `IDLE`，定子电流 11.86 A
- `advantagescope-lower.png`：光标在 +8.0 秒，位置 0.2017 m，状态 `IDLE`，定子电流 11.86 A

截图里位置、定子电流（右侧轴）和两条状态条带都在同一张折线图上。截图和 AdvantageScope 的驱动脚本 `shot.mjs` 一起保存在上面这个目录。

r7 的证据在同目录：

- `advantagescope-r7-reset.png`：光标在 +2.2 秒，位置 0.674 m，电梯正在复位，状态 `IDLE`
- `advantagescope-r7-upper.png`：光标在 +5.9 秒，位置 1.1017 m，状态 `IDLE`，定子电流 11.86 A
- `advantagescope-r7-lower.png`：光标在 +8.0 秒，位置 0.2018 m，状态 `IDLE`，定子电流 11.86 A
- 源日志 `sim-r7-akit_26-12-13_23-37-40.wpilog`，回放日志 `replay-r7-akit_26-12-13_06-37-30_replayed.wpilog`

r8 的证据：

- `advantagescope-r8-reset.png`：光标在 +2.2 秒，位置 0.666 m，电梯正在复位，状态 `IDLE`
- `advantagescope-r8-upper.png`：光标在 +5.9 秒，位置 1.1017 m，状态 `IDLE`，定子电流 11.86 A
- `advantagescope-r8-lower.png`：光标在 +8.0 秒，位置 0.2018 m，状态 `IDLE`，定子电流 11.86 A
- 源日志 `sim-r8-akit_26-12-14_11-47-53.wpilog`

r9 的证据：

- `advantagescope-r9-reset.png`：光标在 +2.2 秒，位置 0.673 m，电梯正在复位，状态 `IDLE`
- `advantagescope-r9-upper.png`：光标在 +5.9 秒，位置 1.1017 m，状态 `IDLE`，定子电流 11.86 A
- `advantagescope-r9-lower.png`：光标在 +8.0 秒，位置 0.1994 m，状态 `IDLE`
- 源日志 `sim-r9-akit_26-12-14_14-58-23.wpilog`，回放日志 `replay-r9-akit_26-12-13_06-37-30_replayed.wpilog`

## 与批准方案的偏差

行为和验收标准不变，以下四处是实施中的修正，随本报告提交确认：

1. **宿主类没有时钟参数**：`Superstructure(Elevator elevator)`。计时都在机构里，宿主类用不到时钟。
2. **等待状态的目标由状态表给出**：`SuperstructureState.targets(state, currentMeters)` 接收当前读数，等待状态返回当前高度。流程不需要为它登记目标来源，宿主类没有 `targetsFrom`。
3. **停止状态的出口**：停止状态的命令在收到新请求时结束，用 `whenComplete()` 回到等待状态。
4. **复位完成的判定**：实施中发现 `setPosition` 生效有延迟——设备仿真热的时候一个周期，冷启动约 0.1 秒。按原方案在 `setPosition` 的同时报告复位完成，宿主类会按带偏置的旧读数锁定等待状态的目标，读数修正后电梯会移向错误的位置。修正为：判定顶住后停止输出，读数与行程下限一致时才报告复位完成（提交 `0439291`）。`ElevatorResetTest` 的用时上限相应放宽到 3 秒和 0.5 秒，给设备仿真冷启动留出时间；单独运行时从行程中部复位仍是约 1.6 秒，已在底部约 0.1 秒。

提交拆成五个而不是四个：复位修正单独一个提交，模板提取是最后一个提交。r7 另加三个提交。

## r7 修订

用户 2026-12-13 的两条 review 意见：

1. **计时改用 WPILib 现成的类。** 核对 alpha-8 的源码后，`MotionTimer` 的两项能力都有官方类对应：`Debouncer` 的上升沿去抖判断是否稳定到位，`Timer` 的 `start()`、`stop()`、`hasElapsed()` 计可运动时间。`MotionTimer` 和 `lib/motion/` 删除，`Elevator` 的构造函数和 `ElevatorAssembly.create` 不再接收时钟参数，`ElevatorQueriesTest` 改用 `SimHooks` 推进时间。
2. **模板和文档只写通用的约束。** 三份模板和 `superstructure-template.md` 只保留跨机构、跨机器人都成立的结构；当前电梯只作为例子，两台车的代号不再出现在模板里；复位一节改为接口继承、机构接入和仿真要补的物理事实，完整实现以电梯为参考。两份 AGENTS 和 `module-template.md` 里由本任务加入的段落同步改成通用表述。

和 r6 相比有一处行为差异：**到位判定早一个控制周期**。`Debouncer` 从上一次不在目标的周期开始计时，`MotionTimer` 从第一次进入目标的周期开始计时，所以实际的稳定时间是 `settleSeconds` 减一个周期（100 Hz 下是 0.19 秒，不是 0.20 秒）。回放里 `Superstructure/State` 的两次到位各早 10 ms。

| 项 | 操作 | 结果 |
| --- | --- | --- |
| 全部测试 | `./gradlew spotlessCheck build` | 118 项中 117 项通过。失败的 `DriveIOSimTest.nativeAdvanceAndModuleTargetsProduceTracking` 单独重跑通过，是已知的偶发失败，本任务没有改动底盘代码 |
| 到位与超时 | `ElevatorQueriesTest` | 4 项通过，新增“进入新的一步后稳定时间重新计算”。`SuperstructureTest` 7 项、`ElevatorResetTest` 6 项、`RobotContainerTest` 9 项通过 |
| 通用性 | 在 `src/` 下搜索 `MotionTimer`；在三份模板、`superstructure-template.md`、`module-template.md` 里搜索 `combat` | 都没有匹配；`lib/` 下只有 `hardware/` |
| REPLAY | 用 r6 的源日志回放，`replay-compare` 比对，再导出状态序列对照 | 86 对输出中 84 对逐样本一致，有分歧的仍是 `Console` 和 `Scheduler/Events`。`replay-compare` 只比较同一时间戳上的样本，状态转移整体平移一个周期时它不会报分歧，导出状态序列后才看到上面说的两次到位各早一个周期 |
| SIM | 用 r6 的 harness 重跑 | `RESET_ACCEPTANCE_PASS`：复位后读数 0 m，上位 1.10 m，下位 0.19 m；状态依次为 `IDLE`、`MOVE_UPPER`、`IDLE`、`MOVE_LOWER`、`IDLE` |
| AdvantageScope | 用应用自己的消息接口打开 r7 的日志并截图 | 3 张截图，见下方路径 |

## r8 修订

用户 2026-12-13 提出把复位做成类、不让每个机构重复实现判定和计时，并要求共用的逻辑不依赖电机厂商。方案经用户 2026-12-14 确认后实施：

- **`LimitReset`、`AbsoluteEncoderReset` 从接口改成类。** 计时、去抖、读取电流和速度、写入零点、确认读数和超时都写在复位类里，只写一次。
- **不依赖电机厂商。** 复位类只通过 `PositionReset.Device` 访问设备（输出电压、写入位置、读位置、读速度、读定子电流），这个接口由机构的真实 IO 实现，不另做电机适配器；电机怎么接线（例如主从跟随）留在 IO 里。
- **电梯的接入。** `ElevatorIOPhoenix` 实现 `Device` 的五个一行方法，另外在构造函数、`reset()`、`setStop()`、`updateInputs()` 四处接入复位对象；原来的判定逻辑和四个状态变量全部删除。五个复位参数收成 `LimitReset.Config`。机构类、仿真 IO 的写法和测试的断言都没有改。

| 项 | 操作 | 结果 |
| --- | --- | --- |
| 逻辑只写一次 | 在 `ElevatorIOPhoenix.java` 里搜索 `Debouncer`、`Timer`、`Math.abs` | 都没有匹配 |
| 不依赖厂商 | 在 `lib/hardware/reset/` 下搜索 `com.ctre.phoenix6` | 没有匹配 |
| 行为不变 | 运行 `ElevatorResetTest`，断言不改 | 6 项全部通过 |
| 全部测试 | `./gradlew spotlessCheck build` | 118 项全部通过 |
| SIM | 用 r6 的 harness 重跑 | `RESET_ACCEPTANCE_PASS`：复位后读数 0.0005 m，上位 1.10 m，下位 0.21 m；状态依次为 `IDLE`、`MOVE_UPPER`、`IDLE`、`MOVE_LOWER`、`IDLE` |
| AdvantageScope | 用应用自己的消息接口打开 r8 的日志并截图 | 3 张截图，见下方路径 |

## r9 修订

用户 2026-12-14 review 后认为上层流程的登记层是过度设计：自己定义了一套状态枚举再映射到 WPILib 的状态，`stage()` 和 `states`、`kinds` 两张表让人不容易看清底层逻辑。方案经用户确认后实施：

- **直接使用 WPILib 的状态机**：状态的标识就是 `machine.addState(...)` 返回的 `State` 对象。每条流程在自己的文件里分三步写：声明状态（命令由根图的 `waiting`、`moving` 模板方法生成）、声明这条流程的故障转移、声明业务转移。根图的 `buildRootGraph()` 只做装配：创建停止状态，逐条调用流程的 `addTo(...)`，设初始状态，返回根图。
- **删除的封装**：`SystemState` 枚举、`states` 和 `kinds` 两张映射表、`stage()`、`stageState()`、`idleState()`、`ready()`，以及状态表 `SuperstructureState`。
- **文件的拆分**：按用户 2026-12-14 确认的方案，把不随流程变化的部分留在 `Superstructure`（装配、状态命令的模板、故障检查、停止状态），电梯流程移到 `ElevatorGraph`。拆分只做代码迁移，不引入新概念；状态和它的转移写在同一个文件里，不再像 r6 那样分成状态表和流程两个文件。`superstructure/` 有四个代码文件。
- **一处小的逻辑调整**：“复位完成、目标锁定之前状态不会结束”改进命令模板，对所有状态生效，等待状态的完成条件因此不再需要引用电梯。对外的行为不变。
- **模板和文档**：`StateTable.java.template` 改为 `RootGraph.java.template`（根图的装配），`Flow.java.template` 改为一条流程的写法；`superstructure/AGENTS.md` 和 `superstructure-template.md` 按新的文件划分改写。

| 项 | 操作 | 结果 |
| --- | --- | --- |
| 行为不变 | 运行 `SuperstructureTest`，只把 5 处状态比较从枚举改为状态名称 | 7 项全部通过 |
| 回放 | 用 r6 的源日志回放，导出 `Superstructure/State` 序列 | 与 r8 的回放结果相同 |
| 全部测试 | `./gradlew spotlessCheck build` | 118 项全部通过 |
| SIM | 用 r6 的 harness 重跑 | `RESET_ACCEPTANCE_PASS`：复位后读数 0.0002 m，上位 1.10 m，下位 0.20 m；状态依次为 `IDLE`、`MOVE_UPPER`、`IDLE`、`MOVE_LOWER`、`IDLE` |
| 文件拆分后 | 重新运行根图测试、整套测试、SIM 和回放 | 行为和拆分前相同：`SuperstructureTest` 7 项通过，118 项全部通过，SIM 通过，回放的状态序列相同 |
| AdvantageScope | 用应用自己的消息接口打开 r9 的日志并截图 | 3 张截图，见下方路径 |

## r10 修订

用户 2026-12-14 提出职责边界的问题：电梯“运行到某个位置”“停止”这类基础命令不应该由上层流程实现，机构多了以后上层流程会膨胀，这也不是它的职责。机构应提供基础的原子命令并屏蔽运动细节，上层流程只负责声明和管理状态机、组装命令、在多机构协调时读取机构状态。方案经用户确认后实施：

- **机构提供基础命令**：`Elevator` 用 `Mechanism.run(...)` 提供 `moveTo(米)`、`hold()`、`stop()`，每周期推进复位、下发目标、判断到位、超时和故障都写在命令里。出现断连、复位超时或运动超时时命令零输出并停下，等上层流程取消。
- **上层流程只装配**：`Superstructure` 删除状态命令的模板、目标锁定和故障检查，只保留装配、请求入口、停止状态和状态日志，从 216 行减到 72 行。`ElevatorGraph` 的两个动作状态直接用 `elevator.moveTo(...)`，等待请求是 `elevator.hold().until(context::hasPending)`，停止状态是 `elevator.stop().until(context::hasPending)`；故障转移读 `elevator::inFault`。
- **请求的提交位置**：实施中发现 `until(...)` 生成的并行组会把已经结束的子命令再运行一次。带副作用的条件（读一次就清掉请求的 `commit()`）第二次读取时等不到请求，等待请求的状态因此不结束。修正为条件只做判断（`hasPending`），提交请求写在状态的 `onExit` 里。
- **行为变化（一处）**：请求一到就提交。复位期间按下按键，状态直接显示为动作状态（例如 `MOVE_UPPER`），电梯在命令内部等复位完成后再下发目标；r9 之前复位期间停在 `IDLE`。
- **日志**：故障原因改由机构记录，键是 `Elevator/FaultReason`（`NONE`、`DISCONNECTED`、`RESET_TIMEOUT`、`MOTION_TIMEOUT`），取代 `Superstructure/FaultReason`。占用电梯的命令名从 `Superstructure/MOVE_UPPER` 这类变为 `Elevator/MoveTo`。
- **测试**：`ElevatorQueriesTest` 改为通过 `moveTo` 命令验证，5 项。`ElevatorResetTest.positionControlWorksAfterReset` 改为通过命令走完整链路，这个用例每个周期等够 10 ms 的真实时间：CTRE 的设备仿真按真实时间运行，不等的话电梯在仿真时间里走得偏慢，会先触发运动超时。`SuperstructureTest` 的断言按新的状态行为更新，意图不变。

| 项 | 操作 | 结果 |
| --- | --- | --- |
| 电梯基础命令 | `ElevatorQueriesTest` | 5 项通过：稳定 0.16 秒不结束、0.24 秒结束；离开容差或发起新的一次运动后重新计稳定时间；可运动 3 秒不超时、5 秒超时并零输出；等待复位 6 秒不超时 |
| 复位后的位置控制 | `ElevatorResetTest` | 6 项通过；位置控制一项通过 `moveTo` 走 `ElevatorIOSim` 完整链路：先复位，再到达 1.10 m 并结束 |
| 根图行为 | `SuperstructureTest` | 7 项通过 |
| 分层 | 在 `superstructure/` 的代码里搜索 `setPositionMeters`、`io.`、`atTarget`、`motionTimedOut` | 没有匹配 |
| 全部测试 | `./gradlew spotlessCheck build`，再强制重跑两遍 | 119 项全部通过，三遍结果相同 |
| SIM | 用 r6 的 harness 重跑 | `RESET_ACCEPTANCE_PASS`：复位后读数 0.0002 m，上位 1.10 m，下位 0.20 m；状态依次为 `IDLE`、`MOVE_UPPER`、`IDLE`、`MOVE_LOWER`、`IDLE` |
| 回放 | 用 r6 的源日志回放，`replay-compare` 比对，再导出状态序列与 r9 的回放对照 | 85 对输出中 81 对逐样本一致。有分歧的 4 对：`Console`、`Scheduler/Events` 与 r9 相同；`Scheduler/Command`、`Scheduler/Requirements` 只是命令名变了，变化的时间点相同。未配对的 2 项是 `Superstructure/FaultReason` 和 `Elevator/FaultReason`。状态序列和变化时刻与 r9 的回放完全相同 |
| AdvantageScope | 用应用自己的消息接口打开 r10 的日志并截图 | 3 张截图，见下方路径 |

r10 的证据：

- `advantagescope-r10-reset.png`：光标在 +2.2 秒，位置 0.682 m，电梯正在复位，状态 `IDLE`
- `advantagescope-r10-upper.png`：光标在 +5.9 秒，位置 1.1017 m，状态 `IDLE`，定子电流 11.84 A
- `advantagescope-r10-lower.png`：光标在 +8.0 秒，位置 0.2017 m，状态 `IDLE`，定子电流 11.86 A
- 源日志 `sim-r10-akit_26-12-14_16-11-13.wpilog`，回放日志 `replay-r10-akit_26-12-13_06-37-30_replayed.wpilog`，比对结果 `replay-compare-r10.txt`，状态对照 `state-r10.csv`

## r11 修订

用户 2026-12-14 确认复位期间按键不会干扰复位之后，要求复位期间屏蔽按键输入：

- **请求入口丢弃复位期间的请求**：`Superstructure` 的 `requestUpper()`、`requestLower()` 在电梯复位完成前不把请求记进上下文。状态在复位期间保持 `IDLE`，复位完成后要重新按键，复位期间按的键不会补执行。
- **故障锁定期间照常接受**：离开停止状态、重新开始复位都靠一个新的请求，所以复位超时后按键仍然有效。接受请求的条件是电梯已复位或处于故障。
- **取代 r10 的一处行为变化**：r10 里“请求一到就提交，复位期间状态显示为动作状态”不再出现，复位期间的状态回到 `IDLE`。
- **测试**：`SuperstructureTest` 新增“复位期间按键被丢弃”。三个在电梯读入输入之前就按键的用例改为先读一次输入，与实车上“先读输入、后处理按键”的顺序一致。

| 项 | 操作 | 结果 |
| --- | --- | --- |
| 复位期间按键被丢弃 | `SuperstructureTest.requestDuringResetIsDiscarded` | 通过：状态保持 `IDLE`，目标为 NaN，复位每周期推进；复位完成后保持当前位置，重新按键才执行 |
| 故障锁定期间接受请求 | `SuperstructureTest.resetTimeoutStopsUntilNewRequest` | 通过：复位超时后新的请求让复位重新开始 |
| 全部测试 | `./gradlew spotlessCheck build` | 119 项全部通过 |
| SIM（标准） | 用 r6 的 harness 重跑 | `RESET_ACCEPTANCE_PASS`：复位后读数 0.0002 m，上位 1.10 m，下位 0.21 m；状态依次为 `IDLE`、`MOVE_UPPER`、`IDLE`、`MOVE_LOWER`、`IDLE` |
| SIM（复位期间按键） | 后台交替按十字键上、下直到复位完成，再等 1 秒，然后重新按键 | 按键 8 次，复位在底部完成（位置 0）；复位完成后等 1 秒，电梯仍停在底部（0.0009 m）；重新按键后到达上位 1.09 m、下位 0.20 m |
| 回放 | 用 r6 的源日志回放，`replay-compare` 比对 | 与 r10 相同：85 对输出中 81 对逐样本一致，有分歧的 4 对都是调度器的记录，其中 `Scheduler/Command`、`Scheduler/Requirements` 只是命令名变了。状态序列和变化时刻与 r9、r10 相同 |
| AdvantageScope | 用应用自己的消息接口打开两份日志并截图 | 4 张截图，见下方路径 |

r11 的证据：

- `advantagescope-r11-press-during-reset.png`：复位期间持续按键的日志，光标在 +4.4 秒。复位期间状态条带一直是 `IDLE`；复位完成后到重新按键之前，位置停在 0，状态 `IDLE`
- `advantagescope-r11-reset.png`：光标在 +2.2 秒，电梯正在复位，状态 `IDLE`
- `advantagescope-r11-upper.png`：光标在 +5.9 秒，位置 1.1017 m，状态 `IDLE`，定子电流 11.84 A
- `advantagescope-r11-lower.png`：光标在 +8.0 秒，位置 0.2072 m，状态 `IDLE`
- 标准流程的源日志 `sim-r11-akit_26-12-14_16-47-32.wpilog`；复位期间按键的源日志 `sim-r11-press-akit_26-12-14_16-47-14.wpilog`，验证脚本 `ResetDuringPressHarness.java` 和 `reset-press-harness.init.gradle`
- 回放日志 `replay-r11-akit_26-12-13_06-37-30_replayed.wpilog`，比对结果 `replay-compare-r11.txt`

## 未验证

| 项 | 理由 |
| --- | --- |
| 实车的复位电压、电流阈值、限位间隙 | 需要上车标定；当前取值来自仿真 |
| Windows、Linux | 本机只有 macOS |
| `AbsoluteEncoderReset` 的运行行为 | main 上有类的实现，但没有机构使用，没有经过运行验证 |
| 自动模式下的复位 | 自动流程不使用上层流程 |

## 观察到但没有处理的现象

- 下位保持时读数停在 0.176 m，目标约 0.201 m，相差 2.5 cm，超过 2 cm 的到位容差。动作在 0.95 秒内完成，之后等待状态锁定当时的位置并保持。这是仿真里电梯在下部的闭环表现，改动前的代码用的是同一组增益，本任务没有调整。
- 下位、上位保持期间电流在 ±60 A 之间短时波动，出现在回零和到位的瞬间。

## 交付状态

等待用户 review r7 到 r11。这些提交都在任务分支上，没有合入 `main`，没有推送。
