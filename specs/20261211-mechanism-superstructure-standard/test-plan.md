# 测试计划

范围：普通单元测试、官方设备仿真、桌面 SIM 和 REPLAY。实车不在本任务范围内。

构建与测试的命令都在任务 worktree 根目录执行：

```sh
JAVA_HOME=/Users/yuhao1118/wpilib/2027_alpha5/jdk ./gradlew spotlessCheck build
```

## 1. 结构（FR-001、FR-002）

| 检查 | 操作 | 预期结果 |
| --- | --- | --- |
| 共用类型按领域存放 | 查看 `src/main/java/frc/robot/lib/` 下的 `hardware/` | `lib/hardware/io/LimitReset.java`、`lib/hardware/io/AbsoluteEncoderReset.java`、`lib/hardware/simulation/HardStopSim.java` 各在自己的领域包里；`lib/` 下没有别的包（r7） |
| `lib/` 只放通用代码，没有大而全的名字 | 查看 `src/main/java/frc/robot/lib/` 的目录名 | 只有按领域命名的包，没有 `util/`、`common/` |
| `subsystems/` 根目录不放共用类型 | 查看 `src/main/java/frc/robot/subsystems/` | 只有 `AGENTS.md` 和各个机构的包 |
| 上层流程的文件 | 查看 `src/main/java/frc/robot/superstructure/` | 有 `AGENTS.md`、`Superstructure.java`、`ElevatorGraph.java`、`ElevatorContext.java`、`SuperstructureConstants.java`，没有其它文件（r9） |
| 上层流程没有额外的状态层 | 在 `Superstructure.java` 里搜索 `EnumMap`、`SystemState`、`StageKind` | 没有匹配（r9） |
| 状态写在流程文件里 | 查看 `ElevatorGraph.addTo(...)` | 这条流程的三个状态、故障转移和业务转移都在这个方法里（r9） |
| 模板引用的类型都存在 | 逐个核对 `Mechanism.java.template` 里出现的类名 | 两个复位接口、`HardStopSim` 在 main 上存在，`Debouncer`、`Timer` 来自 WPILib；查询示例的写法与 `Elevator` 一致 |

## 2. 根图行为（FR-003）

`SuperstructureTest` 用 `FakeElevatorIO`，由真实调度器驱动根图。替身的 `reset` 由测试决定何时把 `initialized` 置真。

| 行为 | 操作 | 预期结果 |
| --- | --- | --- |
| 请求后到达并保持 | 复位完成后请求上位，再把替身的位置设成上位 | 状态依次为 `IDLE`、`MOVE_UPPER`、`IDLE`；电梯最终不被命令占用，目标保持在上位 |
| 移动中改目标 | 请求上位后立即请求下位 | 目标立即变成下位 |
| 超时停止 | 请求上位，位置保持不动 | 超过时限后输出为零，状态为 `FAULT_LATCHED`，待处理的请求被清掉 |
| 超时后恢复 | 接上一行，再请求下位 | 输出恢复，目标为下位 |
| 取消根图 | 请求上位后取消根图 | 输出为零，没有命令占用电梯 |
| 禁用 | 请求上位后把 DriverStation 设为禁用 | 输出为零，没有命令占用电梯 |
| 复位完成后才接受请求 | 替身先不复位，请求上位，之后再让它复位 | 复位完成前状态一直是 `IDLE`，每个周期都在调用复位；复位完成后进入 `MOVE_UPPER` |
| 复位超时 | 替身把 `resetTimedOut` 置真 | 输出为零，状态为 `FAULT_LATCHED`；再请求一次后重新调用复位 |

## 3. 复位（FR-004 到 FR-006）

`ElevatorResetTest` 用 `ElevatorIOPhoenix`，测试自己推进 `ElevatorSim` 并回填设备仿真，不经过 `ElevatorIOSim` 的固定初始条件。

| 场景 | 前提 | 预期结果 |
| --- | --- | --- |
| 从行程中部复位 | 初始 0.6 m，转子位置带 0.3 m 零位偏置，每个周期调用 `reset` | 电梯下降；2 秒内 `initialized` 为真，此时物理位置和读数都是 0 m |
| 从行程顶端复位 | 初始 1.397 m | 5 秒内 `initialized` 为真 |
| 已经在底部 | 初始 0 m | 0.2 秒内 `initialized` 为真 |
| 复位后的位置控制 | 复位完成后调用 `applyGoal(上位)` | 读数到达上位并停住，与零位偏置无关 |
| 复位超时 | 机构模型不设限位，电梯一直下不到底 | 5 秒后 `resetTimedOut` 为真、输出为零；再调用 `reset` 时重新开始计时 |
| 停止后重新计时 | 复位进行 3 秒后调用 `setStop`，再继续复位 | 从重新开始算起 5 秒内不报超时 |

## 4. 复位接口与仿真限位（FR-007）

| 测试 | 场景 | 预期结果 |
| --- | --- | --- |
| `HardStopSimTest` | 位置超出行程两端 | 钳制到对应的端点 |
| `HardStopSimTest` | 顶在下端还向下运动、顶在上端还向上运动 | 速度为 0 |
| `HardStopSimTest` | 在行程内运动，或离开限位方向运动 | 速度不变 |
| 模板阅读 | 对照 `Mechanism.java.template` 的复位一节 | 两种复位各有 IO 接口的继承写法，机构接入的三个查询命名与 spec 3.3 节一致，仿真要补的物理事实写全（r7 起模板不放完整代码） |

`AbsoluteEncoderReset` 在 main 上没有实现它的 IO，不做运行验证。

## 5. 文档（FR-008）

| 检查 | 操作 | 预期结果 |
| --- | --- | --- |
| 本地链接 | 检查 plan 第 7 节列出的文档里的相对链接 | 目标文件都存在 |
| 模板和代码一致 | 对照 `Mechanism.java.template` 的复位一节和查询示例，与 `Elevator.java`、`ElevatorIOPhoenix.java` | 三个复位查询的方法名、查询示例的写法一致 |
| 规则入口 | 从根 `AGENTS.md` 的任务导航能到达上层流程规则和模板 | 链接有效 |

## 6. 整体验证

| 项 | 操作 | 预期结果 |
| --- | --- | --- |
| 全部测试 | 执行上面的构建命令 | 通过，失败、错误、跳过都是 0 |
| SIM | 用项目外的临时 harness 启动机器人，使能遥控，请求上位 | `Superstructure/State` 依次出现 `IDLE`、`MOVE_UPPER`、`IDLE`；`Elevator/Initialized` 在请求前变为真；`Elevator/Position` 到达上位。AdvantageScope 截图保存位置、电流和状态三条曲线 |
| REPLAY | 用上一步的源日志回放，导出 `Superstructure/*`、`Elevator/*` | 回放输出和源日志逐周期一致 |

## 7. r7 增补：WPILib 计时与模板通用（FR-009、FR-010）

| 检查 | 操作 | 预期结果 |
| --- | --- | --- |
| 到位需要稳定时间 | `ElevatorQueriesTest.atTargetNeedsSettleTimeInsideTolerance` | 稳定 0.16 秒不算到位，0.24 秒算到位；离开容差后稳定时间重新计算 |
| 新的一步重新计算稳定时间 | `ElevatorQueriesTest.startMotionRestartsSettleTime` | 已经稳定到位后调用 `startMotion()`，要重新稳定一段时间才到位 |
| 运动超时按可运动时间判定 | `ElevatorQueriesTest` 的超时和被限制两项 | 可运动 5 秒未到位报超时；被限制住的 6 秒不累计 |
| 没有自建的运动计时 | 在 `src/` 下搜索 `MotionTimer`、`lib.motion` | 没有匹配；`lib/` 下只有 `hardware/` |
| 模板不绑定机器人 | 在 `docs/reference/templates/`、`docs/reference/superstructure-template.md`、`docs/reference/module-template.md` 里搜索 `combat` | 没有匹配 |
| 文档不把某个机构的方法名写成规则 | 阅读上面几份文档和两份 AGENTS 里本任务加入的段落 | 查询方法名只作为电梯的例子出现，规则本身不依赖具体机构 |
| 计时改动后的回放 | 用第 6 节的源日志回放并比对，再导出状态序列对照 | `Superstructure/*`、`Elevator/*` 的取值与源日志一致；到位判定比 r6 早一个周期（去抖从上一次不在目标的周期算起） |

## 8. r8 增补：复位类（FR-011）

| 检查 | 操作 | 预期结果 |
| --- | --- | --- |
| 逻辑只写一次 | 在 `ElevatorIOPhoenix.java` 里搜索 `Debouncer`、`Timer`、`Math.abs` | 没有匹配 |
| 行为不变 | 运行 `ElevatorResetTest`，不改任何断言 | 6 项全部通过 |
| 接入只有四处 | 查看 `ElevatorIOPhoenix` 里对复位对象的调用 | 只有构造函数、`reset()`、`setStop()`、`updateInputs()` 四处 |
| 包结构 | 查看 `src/main/java/frc/robot/lib/hardware/` | 有 `reset/`（三个文件）和 `simulation/`，没有 `io/` |
| 共用的复位不依赖厂商 | 在 `lib/hardware/reset/` 下搜索 `com.ctre.phoenix6` | 没有匹配 |
| 接入只有五处 | 查看 `ElevatorIOPhoenix` 里对复位对象的调用和 `PositionReset.Device` 的实现 | `Device` 的五个方法各一行；对复位对象的调用只有构造函数、`reset()`、`setStop()`、`updateInputs()` 四处 |

## 9. r9 增补：上层流程直接使用 WPILib 状态机（FR-002）

| 检查 | 操作 | 预期结果 |
| --- | --- | --- |
| 行为不变 | 运行 `SuperstructureTest`，只把 5 处状态比较从枚举改为状态名称 | 7 项全部通过 |
| 状态序列不变 | 用 r6 的源日志回放，导出 `Superstructure/State` 序列 | 与 r8 的回放结果相同 |
| 全部测试 | 执行上面的构建命令 | 通过 |
| SIM | 复位、上位、下位三个场景 | `RESET_ACCEPTANCE_PASS`，截图 3 张 |

2026-12-14 在 macOS 上执行，以上各项全部通过：`SuperstructureTest` 7 项通过；回放的状态序列和 r8 相同（两次到位各比源日志早一个周期，原因见 r7）；118 项测试全部通过；SIM `RESET_ACCEPTANCE_PASS`，截图 3 张。

## 10. r10 增补：机构提供基础的原子命令（FR-013、FR-002）

| 检查 | 操作 | 预期结果 |
| --- | --- | --- |
| 到位需要稳定时间 | `ElevatorQueriesTest.moveToCompletesOnlyAfterSettlingInsideTolerance` | 通过 `moveTo` 命令验证：稳定 0.16 秒命令不结束，0.24 秒结束 |
| 稳定时间重新计算 | `ElevatorQueriesTest.leavingToleranceRestartsSettleTime`、`newMoveRestartsSettleTime` | 离开容差后、发起新的一次运动后，都要重新稳定一段时间 |
| 运动超时 | `ElevatorQueriesTest.moveTimesOutAfterFourSecondsOfMovableTime` | 可运动 3 秒不超时，5 秒超时：`inFault()` 为真，输出为零 |
| 等复位不计时 | `ElevatorQueriesTest.waitingForResetDoesNotAccumulateMovableTime` | 等待复位 6 秒不超时；复位后可运动满 4 秒才超时 |
| 复位后的位置控制 | `ElevatorResetTest.positionControlWorksAfterReset`，通过 `moveTo` 走 `ElevatorIOSim` | 命令先完成复位，再到达上位并结束 |
| 根图行为 | `SuperstructureTest` | 7 项通过；复位期间的状态是动作状态，目标仍是 NaN，复位每周期推进 |
| 分层 | 在 `superstructure/` 的代码里搜索 `setPositionMeters`、`io.`、`atTarget`、`motionTimedOut` | 没有匹配：上层流程不写目标、不判断到位和超时 |
| 全部测试 | 执行上面的构建命令 | 通过 |
| SIM | 复位、上位、下位三个场景 | `RESET_ACCEPTANCE_PASS`，截图 3 张 |
| 回放 | 用 r6 的源日志回放，导出状态序列 | 与 r9 的回放结果相同 |

## 11. r11 增补：复位期间的按键被丢弃（FR-014）

| 检查 | 操作 | 预期结果 |
| --- | --- | --- |
| 复位期间按键被丢弃 | `SuperstructureTest.requestDuringResetIsDiscarded` | 状态保持 `IDLE`，目标为 NaN，复位每周期推进；复位完成后保持当前位置，重新按键才执行 |
| 故障锁定期间仍接受请求 | `SuperstructureTest.resetTimeoutStopsUntilNewRequest` | 复位超时后，新的请求让复位重新开始 |
| 全部测试 | 执行上面的构建命令 | 通过 |
| SIM（标准） | 复位、上位、下位三个场景 | `RESET_ACCEPTANCE_PASS`，截图 3 张 |
| SIM（复位期间按键） | 后台交替按十字键上、下直到复位完成，再等 1 秒，然后重新按键 | 复位在底部完成；复位完成后电梯留在底部不动；重新按键后到达上位和下位，截图 1 张 |

## 未验证项

| 项 | 理由 |
| --- | --- |
| 实车的复位电压、电流阈值、限位间隙 | 需要上车标定 |
| Windows、Linux | 本机只有 macOS |
| 自动模式下的复位 | 自动流程不使用上层流程 |
| `AbsoluteEncoderReset` 的运行行为 | main 上没有使用它的机构 |

## 执行结果

2026-12-13 在 macOS 上执行，命令都通过。

| 项 | 结果 |
| --- | --- |
| 第 1 节 结构 | 通过 |
| 第 2 节 根图行为 | 7 项全部通过 |
| 第 3 节 复位 | `ElevatorResetTest` 6 项全部通过。用时上限按设备仿真冷启动放宽：从行程中部 3 秒、已在底部 0.5 秒；单独运行时实测约 1.6 秒和 0.1 秒 |
| 第 4 节 复位接口与仿真限位 | `HardStopSimTest` 3 项通过；模板阅读通过 |
| 第 5 节 文档 | 通过 |
| 第 6 节 全部测试 | 117 项中 116 项通过；失败的 `VisionSimTest.fieldMapShowsModelPoseAndCameraMounts` 单独重跑通过，本任务没有改动视觉代码 |
| 第 6 节 SIM | `RESET_ACCEPTANCE_PASS`，截图 3 张 |
| 第 6 节 REPLAY | 86 对输出中 84 对逐字节一致，其余 2 对的差异是时间戳和 JSON 键顺序 |

详见 [验收报告](report.md)。

r7（2026-12-13）在 macOS 上执行：

| 项 | 结果 |
| --- | --- |
| 第 7 节 到位与超时 | `ElevatorQueriesTest` 4 项通过 |
| 第 7 节 结构与通用性 | 通过：`src/` 下没有 `MotionTimer`，`lib/` 下只有 `hardware/`；模板和模板说明里搜索 `combat` 没有匹配 |
| 第 7 节 回放 | 86 对输出中 84 对逐样本一致；`Superstructure/State` 的两次到位各比源日志早一个周期（10 ms），原因见 report 的 r7 一节 |
| 第 6 节 全部测试 | 118 项中 117 项通过；失败的 `DriveIOSimTest.nativeAdvanceAndModuleTargetsProduceTracking` 单独重跑通过，本任务没有改动底盘代码 |
| 第 6 节 SIM | `RESET_ACCEPTANCE_PASS`，截图 3 张 |

r8（2026-12-14）在 macOS 上执行：

| 项 | 结果 |
| --- | --- |
| 第 8 节 逻辑只写一次 | 通过：`ElevatorIOPhoenix.java` 里搜索 `Debouncer`、`Timer`、`Math.abs` 都没有匹配 |
| 第 8 节 行为不变 | `ElevatorResetTest` 6 项通过。只把两处参数访问改成 `config.limitReset().timeoutSeconds()`，断言没有改 |
| 第 8 节 接入只有五处 | 通过：`Device` 的五个方法各一行；对复位对象的调用只有构造函数、`reset()`、`setStop()`、`updateInputs()` 四处 |
| 第 8 节 包结构、不依赖厂商 | 通过：`lib/hardware/` 下只有 `reset/` 和 `simulation/`；`reset/` 下没有 `com.ctre.phoenix6` |
| 第 6 节 全部测试 | 118 项全部通过 |
| 第 6 节 SIM | `RESET_ACCEPTANCE_PASS`，截图 3 张 |

r10（2026-12-14）在 macOS 上执行：

| 项 | 结果 |
| --- | --- |
| 第 10 节 电梯基础命令 | `ElevatorQueriesTest` 5 项通过 |
| 第 10 节 复位后的位置控制 | 通过。这个用例的每个周期等够 10 ms 的真实时间：CTRE 的设备仿真按真实时间运行，不等的话电梯在仿真时间里走得偏慢，会先触发运动超时 |
| 第 10 节 根图行为 | `SuperstructureTest` 7 项通过 |
| 第 10 节 分层 | 通过 |
| 第 6 节 全部测试 | 119 项全部通过，连跑三遍 |
| 第 6 节 SIM | `RESET_ACCEPTANCE_PASS`，截图 3 张 |
| 第 6 节 REPLAY | 85 对输出中 81 对逐样本一致。有分歧的 4 对：`Console`、`Scheduler/Events` 与 r9 相同；`Scheduler/Command`、`Scheduler/Requirements` 是命令名变了（占用电梯的命令从上层的状态命令变成 `Elevator/MoveTo`），变化的时间点相同。未配对的 2 项是 `Superstructure/FaultReason` 和 `Elevator/FaultReason`，故障原因改由机构记录。状态序列和变化时刻与 r9 的回放相同 |

r11（2026-12-14）在 macOS 上执行：

| 项 | 结果 |
| --- | --- |
| 第 11 节 复位期间按键被丢弃 | 通过 |
| 第 11 节 故障锁定期间仍接受请求 | 通过 |
| 第 6 节 全部测试 | 119 项全部通过 |
| 第 6 节 SIM（标准） | `RESET_ACCEPTANCE_PASS`，截图 3 张 |
| 第 6 节 SIM（复位期间按键） | 通过：按键 8 次，复位在底部完成；复位完成后等 1 秒，电梯仍停在底部（0.0009 m）；重新按键后到达上位 1.09 m、下位 0.20 m，截图 1 张 |
